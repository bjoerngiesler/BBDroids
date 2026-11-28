#include "RemoteSubsys.h"
#include "BuilderID.h"
#include "Secrets.h"
#include <WiFi.h>
#include "nvs_flash.h"
#include "nvs.h"

extern bool isLeftRemote;

using namespace bb::rmt;

RemoteSubsys RemoteSubsys::inst;

const std::string RemoteSubsys::INTERREMOTE_PROTOCOL_NAME = "default";
static const ProtocolType INTERREMOTE_PROTOCOL_TYPE = MONACO_ESPNOW;
static const char* STORAGE_NAMESPACE = "rss";

static const char *HELP = 
"This subsystem encapsulates the BBRemote library.\n" \
"Commands:\n" \
"\tlist                                 List all stored protocols\n"\
"\tcreate <type>                        Shutdown current protocol (if not interremote) and create new of type <type> (X/E/B/U/S/D/d)\n"\
"\tload {current|inter} <name>          Shutdown current protocol and load the named one\n"\
"\tstore {current|inter} <name>         Store current protocol under the given name\n"\
"\terase {all|<name>}                   Erase storage under the given name\n"\
"\tdiscover {current|inter}             Run discovery on current\n"\
"\tinfo {current|inter}                 Print information on the given protocol (paired nodes, etc)\n"\
"\tpair {current|inter} {<name>|<addr>} Pair the given protocol with the given name/addr (must have been discovered earlier)\n"
"\tprint_storage                        Print a description of storage contents\n"\
"\tcommit_storage                       Write storage to flash\n";


// One NVS key per storage item: "proto_dir" for the directory, "proto_<n>" for the block in slot n.
static void storageKey(uint8_t index, char key[NVS_KEY_NAME_MAX_SIZE]) {
    if(index == ProtocolFactory::STORAGE_DIRECTORY_INDEX) snprintf(key, NVS_KEY_NAME_MAX_SIZE, "proto_dir");
    else snprintf(key, NVS_KEY_NAME_MAX_SIZE, "proto_%u", (unsigned int)index);
}

bool RemoteSubsys::memoryRead(uint8_t index, void* data, size_t size) {
    nvs_handle_t handle;
    esp_err_t err;
    char key[NVS_KEY_NAME_MAX_SIZE];
    storageKey(index, key);

    err = nvs_open(STORAGE_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        bb::printf("Error (%s) opening NVS handle!\n", esp_err_to_name(err));
        return false;
    }

    size_t storedSize = size; // in: buffer size, out: stored size
    err = nvs_get_blob(handle, key, data, &storedSize);
    nvs_close(handle);
    if (err != ESP_OK) {
        bb::printf("Reading %s: %s\n", key, esp_err_to_name(err));
        return false;
    }
    if (storedSize != size) {
        bb::printf("Reading %s: stored size %d, expected %d\n", key, storedSize, size);
        return false;
    }
    return true;
}

bool RemoteSubsys::memoryWrite(uint8_t index, const void* data, size_t size) {
    nvs_handle_t handle;
    esp_err_t err;
    char key[NVS_KEY_NAME_MAX_SIZE];
    storageKey(index, key);

    err = nvs_open(STORAGE_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        bb::printf("Error (%s) opening NVS handle!\n", esp_err_to_name(err));
        return false;
    }

    bb::printf("Saving %d bytes to %s...\n", size, key);
    err = nvs_set_blob(handle, key, data, size);
    if (err != ESP_OK) {
        bb::printf("Failed to write %s (%s)!\n", key, esp_err_to_name(err));
        nvs_close(handle);
        return false;
    }

    err = nvs_commit(handle);
    if (err != ESP_OK) {
        bb::printf("Failed to commit %s (%s)\n", key, esp_err_to_name(err));
        nvs_close(handle);
        return false;
    }

    nvs_close(handle);
    return true;
}

// Brings up WiFi for Monaco/UDP (called by MUDPProtocol::init(), see Secrets.h). Blocks up to 15 s while joining.
static bool udpNetworkSetup(MUDPProtocol& proto) {
    if(BBR_WIFI_AP_MODE) {
        if((WiFi.getMode() & WIFI_AP) == 0) {
            WiFi.mode(WIFI_AP_STA); // keep the station interface, ESP-NOW uses it
            if(!WiFi.softAP(BBR_WIFI_SSID, BBR_WIFI_PASSWORD)) {
                bb::printf("Could not start access point \"%s\"\n", BBR_WIFI_SSID);
                return false;
            }
            bb::printf("Access point \"%s\" started at %s\n", BBR_WIFI_SSID, WiFi.softAPIP().toString().c_str());
        }
        proto.setInterface(WiFi.softAPIP().toString().c_str());
        return true;
    }

    if(WiFi.status() != WL_CONNECTED) {
        if(strlen(BBR_WIFI_SSID) == 0) {
            bb::printf("No WiFi configured -- set BBR_WIFI_SSID in include/Secrets.h\n");
            return false;
        }
        bb::printf("Joining WiFi \"%s\"...", BBR_WIFI_SSID);
        WiFi.mode(WIFI_STA);
        WiFi.begin(BBR_WIFI_SSID, BBR_WIFI_PASSWORD);
        for(int i=0; i<150 && WiFi.status() != WL_CONNECTED; i++) delay(100);
        if(WiFi.status() != WL_CONNECTED) {
            bb::printf(" failed (status %d)\n", WiFi.status());
            return false;
        }
        bb::printf(" connected, IP %s\n", WiFi.localIP().toString().c_str());
    }
    proto.setInterface(WiFi.localIP().toString().c_str());
    return true;
}

// Storage used to be one big blob under "proto_s" (up to ~90 KB). Remove it so it doesn't occupy NVS space
// next to the per-block keys. Its contents can't be read by the per-block format anyway.
static void removeLegacyStorage() {
    nvs_handle_t handle;
    if(nvs_open(STORAGE_NAMESPACE, NVS_READWRITE, &handle) != ESP_OK) return;
    if(nvs_erase_key(handle, "proto_s") == ESP_OK) {
        nvs_commit(handle);
        bb::printf("Removed legacy protocol storage blob\n");
    }
    nvs_close(handle);
}


Result RemoteSubsys::initialize() {
    if(operationStatus() != RES_SUBSYS_NOT_INITIALIZED) {
        bb::printf("Already initialized!\n");
        return RES_SUBSYS_ALREADY_INITIALIZED;
    }

    removeLegacyStorage();
    setupButtonParams();
    MUDPProtocol::setNetworkSetupCallback(udpNetworkSetup);
    ProtocolFactory::setMemoryReadFunction(memoryRead);
    ProtocolFactory::setMemoryWriteFunction(memoryWrite);
    Protocol::setTransmitFrequencyHz(25);

    interremote_ = nullptr;
    current_ = nullptr;

    // first setup interremote
    bb::printf("Loading protocol \"%s\"\n", INTERREMOTE_PROTOCOL_NAME.c_str());
    interremote_ = ProtocolFactory::loadProtocol(INTERREMOTE_PROTOCOL_NAME);
    if(interremote_ == nullptr) {
        bb::printf("Loading failed, creating new\n");
        interremote_ = ProtocolFactory::getOrCreateProtocol(INTERREMOTE_PROTOCOL_TYPE);
        if(interremote_ == nullptr) {
            bb::printf("Couldn't load, get, or create protocol of type %c\n", INTERREMOTE_PROTOCOL_TYPE);
            return RES_SUBSYS_HW_DEPENDENCY_MISSING;
        }
        if(interremote_->nodeName().empty()) {
            bb::printf("Initializing interremote protocol at 0x%x\n", interremote_);
            interremote_->init(isLeftRemote ? "LeftRemote" : "RightRemote");
            interremote_->setPairingCallback([this](Protocol* p,const NodeDescription& n) {this->protocolPairedCB(p, n);});
        } else {
            bb::printf("Interremote protocol init already failed during loading, not retrying\n");
        }
    }
    // else: loadProtocol() only returns protocols that it has initialized successfully.

    if(ProtocolFactory::lastUsedProtocolName() != INTERREMOTE_PROTOCOL_NAME && ProtocolFactory::lastUsedProtocolName() != "") {
        bb::printf("Loading protocol %s\n", ProtocolFactory::lastUsedProtocolName().c_str());
        current_ = ProtocolFactory::loadLastUsedProtocol();
        if(current_ == nullptr) {
            bb::printf("Loading failed, using interremote\n");
            current_ = interremote_;
        }
    } else {
        bb::printf("Last stored protocol is interremote, so just using that.\n");
        current_ = interremote_;
    }

    if(std::find(ProtocolFactory::storedProtocolNames().begin(),
                 ProtocolFactory::storedProtocolNames().end(),
                 INTERREMOTE_PROTOCOL_NAME) == ProtocolFactory::storedProtocolNames().end()) {
        bb::printf("Interremote protocol not stored, storing it now\n");
        if(storeInterremote() == false) {
            bb::printf("Storing interremote protocol failed\n");
            return RES_SUBSYS_HW_DEPENDENCY_MISSING;
        }
    }

    interremote_->setBuilderId(BUILDER_ID);
    interremote_->setStationId(0);
    interremote_->setStationDetail(isLeftRemote ? PACKET_SOURCE_LEFT_REMOTE : PACKET_SOURCE_RIGHT_REMOTE);

    current_->setBuilderId(BUILDER_ID);
    current_->setStationId(0);
    current_->setStationDetail(isLeftRemote ? PACKET_SOURCE_LEFT_REMOTE : PACKET_SOURCE_RIGHT_REMOTE);

    initialized_ = true;

    return Subsystem::initialize("rss", "Remote Subsystem",  HELP);
}

Result RemoteSubsys::start() {
    return Subsystem::start();
}

Result RemoteSubsys::stop() {
    return Subsystem::stop();
}

bool RemoteSubsys::storeCurrent(const std::string& name) {
    currentName_ = name;
    return ProtocolFactory::storeProtocol(name, current_);
}

bool RemoteSubsys::storeInterremote() {
    return ProtocolFactory::storeProtocol(INTERREMOTE_PROTOCOL_NAME, interremote_);
}

bool RemoteSubsys::store() {
    if(storeCurrent(current_->storageName()) == false) return false;
    if(storeInterremote() == false) return false;
    return true;
}

Protocol* RemoteSubsys::createProtocol(ProtocolType type) {
    if(type == interremote_->protocolType()) {
        return nullptr;
    }
    Protocol *proto = ProtocolFactory::getOrCreateProtocol(type);
    if(proto == nullptr) {
        return nullptr;
    }
    if(current_ != nullptr && current_ != interremote_) {
        delete current_;
    }
    current_ = proto;
    current_->init(isLeftRemote ? "LeftRemote" : "RightRemote");
    current_->setStorageName(nextProtocolName());
    current_->setPairingCallback([this](Protocol* p,const NodeDescription& n) {this->protocolPairedCB(p, n);});

    if(currentChangedCB_ != nullptr) {
        currentChangedCB_(current_);
    }

    return current_;
}

std::string RemoteSubsys::nextProtocolName() {
    int idx = 1;
    std::string name;
    while(true) {
        name = "Config" + std::to_string(idx);
        std::vector<std::string> storedNames = ProtocolFactory::storedProtocolNames();
        bool found = false;
        for(auto n: storedNames) {
            if(n == name) {
                found = true;
                break;
            } 
        }
        if(current_->storageName() == name) {
            found = true;
        }
        if(!found) {
            return name;
        }
        idx++;
    }
}



Result RemoteSubsys::step() {
    if(interremote_ == nullptr) return RES_SUBSYS_HW_DEPENDENCY_MISSING;
    interremote_->step();
    if(current_ != nullptr && current_ != interremote_) {
        current_->step();
    }
    return RES_OK;
}

Result RemoteSubsys::handleConsoleCommand(const std::vector<String>& words, ConsoleStream* stream) {
    if(words.size() == 0) return RES_CMD_INVALID_ARGUMENT;

    if(words[0] == "list") {
        std::vector<std::string> storedNames = ProtocolFactory::storedProtocolNames();
        stream->printf("Stored protocols: %d\n", storedNames.size());
        for(auto s: storedNames) stream->printf("\t\"%s\"\n", s.c_str());
        return RES_OK;
    }

    if(words[0] == "print_storage") {
        if(words.size() != 1) return RES_CMD_INVALID_ARGUMENT_COUNT;

        ProtocolFactory::printStorage();
        return RES_OK;
    }

    if(words[0] == "commit_storage") {
        if(words.size() != 1) return RES_CMD_INVALID_ARGUMENT_COUNT;

        ProtocolFactory::commit();
        return RES_OK;
    }

    if(words[0] == "erase") {
        if(words.size() != 2) return RES_CMD_INVALID_ARGUMENT_COUNT;

        if(words[1] == "all") {
            if(ProtocolFactory::eraseAll() == true) {
                return RES_OK;
            } else {
                return RES_SUBSYS_HW_DEPENDENCY_MISSING;
            }
        } else {
            if(ProtocolFactory::eraseProtocol(words[1].c_str()) == true) {
                return RES_OK;
            } else {
                return RES_SUBSYS_HW_DEPENDENCY_MISSING;
            }
        }
    }

    if(words[0] == "create") {
        if(words.size() != 2) return RES_CMD_INVALID_ARGUMENT_COUNT;

        ProtocolType type = (ProtocolType)words[1][0];
        if(type == interremote_->protocolType()) {
            stream->printf("Refuse to create new protocol of type '%c' as it's also the interremote protocol.\n", type);
            return RES_CMD_INVALID_ARGUMENT;
        }
        Protocol *proto = createProtocol(type);
        if(proto == nullptr) {
            stream->printf("createProtocol() returns nullptr\n");
            return RES_SUBSYS_RESOURCE_NOT_AVAILABLE;
        }
        return RES_OK;
    }

    if(words[0] == "load") {
        if(words.size() != 3) return RES_CMD_INVALID_ARGUMENT_COUNT;
        const String& name = words[2];
        
        if(words[1] == "current") {
            Protocol *proto = ProtocolFactory::loadProtocol(name.c_str());
            if(proto == nullptr) {
                stream->printf("Protocol is null\n");
                return RES_SUBSYS_RESOURCE_NOT_AVAILABLE;
            }

            if(current_ != proto && current_ != interremote_) {
                stream->printf("Destroying current\n");
                ProtocolFactory::destroyProtocol(&current_);
            } else {
                if(current_ == proto) { stream->printf("not deleting, the new one is the current_\n"); }
                if(current_ == interremote_) { stream->printf("not deleting, the old one is the interremote_\n"); }
            }
            current_ = proto;
            
            if(currentChangedCB_ != nullptr) currentChangedCB_(current_);
        } else {
            stream->printf("Changing inter currently not implemented\n");
        }

        return RES_OK;
    }

    if(words[0] == "store") {
        if(words.size() != 3) return RES_CMD_INVALID_ARGUMENT_COUNT;

        Protocol *proto = (words[1]=="current" ? current_ : (words[1]=="inter" ? interremote_ : nullptr));
        const String& name = words[2];
        if(proto == nullptr) {
            stream->printf("Protocol is null\n");
            return RES_SUBSYS_RESOURCE_NOT_AVAILABLE;
        }

        if(ProtocolFactory::storeProtocol(name.c_str(), proto) == true) return RES_OK;

        return RES_CMD_FAILURE;
    }

    if(words[0] == "discover") {
        if(words.size() != 2) return RES_CMD_INVALID_ARGUMENT_COUNT;

        Protocol *proto = (words[1]=="current" ? current_ : (words[1]=="inter" ? interremote_ : nullptr));

        if(proto == nullptr) {
            stream->printf("Protocol is null\n");
            return RES_SUBSYS_RESOURCE_NOT_AVAILABLE;
        }
        proto->discoverNodes();
        stream->printf("%d nodes discovered\n", proto->numDiscoveredNodes());
        for(int i=0; i<current_->numDiscoveredNodes(); i++) {
            const NodeDescription& descr = proto->discoveredNode(i);
            stream->printf("    Name: %s Addr: %s (configurator: %s receiver: %s transmitter: %s)\n", 
                std::string(descr.name).c_str(), descr.addr.toString().c_str(),
                descr.isConfigurator ? "true" : "false",
                descr.isReceiver ? "true" : "false",
                descr.isTransmitter ? "true" : "false");
        }
        return RES_OK;
    }

    if(words[0] == "pair") {
        if(words.size() != 3) return RES_CMD_INVALID_ARGUMENT_COUNT;

        Protocol *proto = (words[1]=="current" ? current_ : (words[1]=="inter" ? interremote_ : nullptr));
        if(proto == nullptr) {
            stream->printf("%s is nullptr.\n", words[1].c_str());
            return RES_OK;
        }

        if(proto->numDiscoveredNodes() == 0) {
            stream->printf("%s has no discovered nodes.\n", words[1].c_str());
            return RES_OK;
        }

        NodeDescription nd; bool found = false;
        for(int i=0; i<proto->numDiscoveredNodes(); i++) {
            nd = proto->discoveredNode(i);
            if(nd.name == words[2] || nd.addr.toString() == words[2].c_str()) {
                found = true;
                break;
            }
        }
        if(found == false) {
            stream->printf("Couldn't find %s in list of discovered nodes - try \"info\".", words[2].c_str());
            return RES_OK;
        }
        stream->printf("Pairing with %s... ", words[2].c_str());
        if(proto->pairWith(nd) == true) {
            stream->printf("Success.\n");
            return RES_OK;
        } else {
            stream->printf("Error.\n");
            return RES_SUBSYS_COMM_ERROR;
        }
    }

    if(words[0] == "unpair") {
        if(words.size() != 3) return RES_CMD_INVALID_ARGUMENT_COUNT;

        Protocol *proto = (words[1]=="current" ? current_ : (words[1]=="inter" ? interremote_ : nullptr));
        if(proto == nullptr) {
            stream->printf("%s is nullptr.\n", words[1].c_str());
            return RES_OK;
        }

        const std::vector<NodeDescription>& pairedNodes = proto->pairedNodes();

        if(pairedNodes.empty()) {
            stream->printf("%s has no paired nodes.\n", words[1].c_str());
            return RES_OK;
        }

        NodeDescription nd; bool found = false;
        for(int i=0; i<pairedNodes.size(); i++) {
            nd = pairedNodes[i];
            if(nd.name == words[2] || nd.addr.toString() == words[2].c_str()) {
                found = true;
                break;
            }
        }
        if(found == false) {
            stream->printf("Couldn't find %s in list of paired nodes - try \"info\".", words[2].c_str());
            return RES_OK;
        }

        stream->printf("Unpairing from %s... ", words[2].c_str());
        if(proto->unpairFrom(nd) == true) {
            stream->printf("Success.\n");
            return RES_OK;
        } else {
            stream->printf("Error.\n");
            return RES_SUBSYS_COMM_ERROR;
        }
    }

    if(words[0] == "info") {
        if(words.size() != 2) return RES_CMD_INVALID_ARGUMENT_COUNT;

        bb::rmt::ProtocolDescription descr;

        Protocol *proto = (words[1]=="current" ? current_ : (words[1]=="inter" ? interremote_ : nullptr));
        if(proto != nullptr) {
            proto->describe(descr);
            stream->printf(protocolDescriptionToString(descr).c_str());
            return RES_OK;
        }

        if(ProtocolFactory::describeStoredProtocol(words[1].c_str(), descr) == true) {
            stream->printf(protocolDescriptionToString(descr).c_str());
            return RES_OK;
        }

        stream->printf("Protocol %s not found.\n", words[1].c_str());
        return RES_SUBSYS_NO_SUCH_SUBSYS;
    }

    return Subsystem::handleConsoleCommand(words, stream);
}


void RemoteSubsys::setCurrentChangedCB(std::function<void(Protocol*)> currentChangedCB) {
    currentChangedCB_ = currentChangedCB;
}

bool RemoteSubsys::loadCurrent(const std::string& name) {
    Protocol *proto;
    if(name == INTERREMOTE_PROTOCOL_NAME) proto = interremote_;
    else proto = ProtocolFactory::loadProtocol(name.c_str());
    if(proto == nullptr) {
        bb::printf("Protocol is null\n");
        return false;
    }

    Protocol *needsDestruction = nullptr;

    if(current_ != proto && current_ != interremote_) {
        bb::printf("Current needs destruction\n");
        needsDestruction = current_;
    } else {
        if(current_ == proto) { bb::printf("not deleting, the new one is the current_\n"); }
        if(current_ == interremote_) { bb::printf("not deleting, the old one is the interremote_\n"); }
    }
    current_ = proto;
            
    if(currentChangedCB_ != nullptr) currentChangedCB_(current_);

    if(needsDestruction != nullptr) {
        ProtocolFactory::destroyProtocol(&needsDestruction);
        bb::printf("current destroyed\n");
    }

    if(ProtocolFactory::lastUsedProtocolName() != current_->storageName()) {
        bb::printf("Setting last used protocol name to \"%s\"\n", current_->storageName().c_str());
        ProtocolFactory::setLastUsedProtocolName(current_->storageName());
        ProtocolFactory::commit();
    }

    return true;
}

void RemoteSubsys::protocolPairedCB(Protocol* proto, const NodeDescription& node) {
    if(proto == interremote_) {
        bb::printf("New node paired with interremote: %s\n", node.addr.toString().c_str());
        storeInterremote();
        ProtocolFactory::commit();
    } else if(proto == current_) {
        bb::printf("New node paired with current: %s\n", node.addr.toString().c_str());
        if(current_->storageName() == "") {
            bb::printf("Can't store current as storage name is \"\"\n");
        } else {
            storeCurrent(current_->storageName());
            ProtocolFactory::commit();
        }   
    } else {
        bb::printf("Received pairing CB from protocol %x, which is neither current nor inter - ignoring\n", proto);
    }
}


bb::ConfigStorage::HANDLE RemoteSubsys::buttonParamsHandle_;

static const char* BUTTON_PARAM_NAMES[5] = {"btn1_mode", "btn2_mode", "btn3_mode", "btn4_mode", "btnjoy_mode"};

void RemoteSubsys::setupButtonParams() {
    for(int i=0; i<5; i++) {
        addParameter(BUTTON_PARAM_NAMES[i], "Button mode: 0 = immediate, 1 = toggle", buttonParams_.mode[i], 1);
    }
    addParameter("incr_rot_btn", "Button for incremental rotation: 0..3 = Button 1..4, 4 = Joy, 8 = none",
                 buttonParams_.incrRotBtn, Input::BUTTON_NONE);

    buttonParamsHandle_ = ConfigStorage::storage.reserveBlock("rbtn", sizeof(buttonParams_), (uint8_t*)&buttonParams_);
    if(ConfigStorage::storage.blockIsValid(buttonParamsHandle_)) {
        ConfigStorage::storage.readBlock(buttonParamsHandle_);
    } else {
        bb::printf("Button parameters not stored yet, using defaults\n");
        ConfigStorage::storage.writeBlock(buttonParamsHandle_);
    }
    applyButtonParams();
}

// Sanitize and push the parameters into Input.
void RemoteSubsys::applyButtonParams() {
    for(int i=0; i<5; i++) {
        if(buttonParams_.mode[i] > Input::BUTTON_MODE_TOGGLE) buttonParams_.mode[i] = Input::BUTTON_MODE_IMMEDIATE;
        Input::inst.setButtonMode(Input::Button(i), Input::ButtonMode(buttonParams_.mode[i]));
    }
    // Only function buttons can do incremental rotation, not Confirm/Left/Right.
    if(buttonParams_.incrRotBtn > Input::BUTTON_JOY) buttonParams_.incrRotBtn = Input::BUTTON_NONE;
    Input::inst.setIncrementalRot(Input::Button(buttonParams_.incrRotBtn));
}

void RemoteSubsys::parameterChangedCallback(const String& name) {
    if(name == "incr_rot_btn" || name.endsWith("_mode")) applyButtonParams();
}

bool RemoteSubsys::setButtonFunction(Input::Button btn, Input::ButtonMode mode, bool incrementalRot) {
    if(btn > Input::BUTTON_JOY) return false;
    buttonParams_.mode[btn] = mode;
    if(incrementalRot) buttonParams_.incrRotBtn = btn;
    else if(buttonParams_.incrRotBtn == unsigned(btn)) buttonParams_.incrRotBtn = Input::BUTTON_NONE;
    applyButtonParams();
    if(ConfigStorage::storage.writeBlock(buttonParamsHandle_) != RES_OK) return false;
    return ConfigStorage::storage.commit() == RES_OK;
}
