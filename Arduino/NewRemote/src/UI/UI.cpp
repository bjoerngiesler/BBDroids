#include "UI/UI.h"

static const uint8_t BATTERY_W = 44;   // top bar: "100%" + battery symbol
#include "UI/Icons.h"
#include <algorithm>
#include "Todo/RRemote.h"
#include "RemoteSubsys.h"

UI UI::ui;

UI::UI() {
    message_ = make_shared<MessageWidget>();
    message_->setTitle("?");

    remoteVisL_ = make_shared<RemoteVisWidget>();
    remoteVisL_->setRepresentsLeftRemote(true);
    remoteVisL_->setName("Left");
    remoteVisR_ = make_shared<RemoteVisWidget>();
    remoteVisR_->setRepresentsLeftRemote(false);
    remoteVisR_->setName("Right");

    droidVis_ = make_shared<DroidVisWidget>();
    droidVis_->setName("Droid");

    mainVis_ = make_shared<RotaWidget>();
    mainVis_->addWidget(remoteVisL_);
    mainVis_->addWidget(remoteVisR_);
    mainVis_->addWidget(droidVis_);
    //mainVis_->showFirst();

    // Top bar: title on the left (scrolls if too long), battery on the right. Both draw their part of the
    // accent separator line below.
    const Theme& theme = Theme::current();
    battery_ = make_shared<BatteryWidget>();
    battery_->setSize(BATTERY_W, Display::CHAR_HEIGHT);
    battery_->setPosition(Display::DISPLAY_WIDTH - BATTERY_W, 0);
    battery_->setFrameColor(theme.accent);

    topLabel_ = make_shared<Label>();
    topLabel_->setSize(Display::DISPLAY_WIDTH - BATTERY_W, Display::CHAR_HEIGHT);
    topLabel_->setPosition(0, 0);
    topLabel_->setFrameType(Label::FRAME_BOTTOM);
    topLabel_->setFrameColor(theme.accent);
    topLabel_->setJustification(Label::LEFT_JUSTIFIED, Label::VER_CENTERED);
    topLabel_->setClipsText();
    topLabel_->setTitle("Top Label");

    lockedLabel_ = make_shared<Label>();
    lockedLabel_->setSize(Display::DISPLAY_WIDTH - BATTERY_W, Display::CHAR_HEIGHT);
    lockedLabel_->setPosition(0, 0);
    lockedLabel_->setFrameType(Label::FRAME_BOTTOM);
    lockedLabel_->setFrameColor(theme.accent);
    lockedLabel_->setBackgroundColor(Display::DARKBLUE);
    lockedLabel_->setTitle("LOCKED");
  
    bottomLabel_ = make_shared<Label>();
    bottomLabel_->setSize(Display::DISPLAY_WIDTH, Display::CHAR_HEIGHT+4);
    bottomLabel_->setPosition(0, Display::DISPLAY_HEIGHT-Display::CHAR_HEIGHT-3);
    bottomLabel_->setJustification(Label::LEFT_JUSTIFIED, Label::BOTTOM_JUSTIFIED);
    bottomLabel_->setFrameType(Label::FRAME_TOP);
    bottomLabel_->setFrameColor(theme.accent);
    bottomLabel_->setTitle("");
  
    // Bottom bar: current protocol, then link quality for the other remote and the droid.
    // (No bar for our own link -- if that's dead, we have bigger problems.)
    protocolIcon_ = make_shared<ProtocolIconWidget>();
    protocolIcon_->setSize(25, 11);
    protocolIcon_->setPosition(2, Display::DISPLAY_HEIGHT - 12);
    rightSignal_ = make_shared<SignalWidget>();
    droidSignal_ = make_shared<SignalWidget>();
    int sx = 29;
    for(auto& sig: {rightSignal_, droidSignal_}) {
        sig->setSize(25, 12);
        sig->setPosition(sx, Display::DISPLAY_HEIGHT - 12);
        sx += 27;
    }
    rightSignal_->setChar('R');
    droidSignal_->setChar('D');
  
    valueDialog_ = make_shared<Dialog>();
    valueDialog_->setTitle("Hi! :-)");
    valueDialog_->setValue(5);
    valueDialog_->setRange(0, 10);  

    mixCurveDialog_ = make_shared<MixCurveDialog>();
    mixDiagram_ = make_shared<MixDiagramWidget>();
    confirmDialog_ = make_shared<ConfirmDialog>();
    buttonModeDialog_ = make_shared<ButtonModeDialog>();
    paramEditDialog_ = make_shared<ParamEditDialog>();
    channelDialog_ = make_shared<ChannelDialog>();
}

void UI::start() {
    populateMenus();
    showMain();
    drawGUI();
    delay(10);
    if(mainWidget_ != nullptr)
        mainWidget_->setNeedsFullRedraw();
    protocolIcon_->setNeedsFullRedraw();
    droidSignal_->setNeedsFullRedraw();
    rightSignal_->setNeedsFullRedraw();
    topLabel_->setNeedsFullRedraw();
    bottomLabel_->setNeedsFullRedraw();
}

void UI::setMainWidget(Widget* widget) {
    mainWidget_ = widget;
    if(widget == nullptr) {
        setTopTitle("No main");
        return;
    }

    mainWidget_->setPosition(Display::MAIN_X, Display::MAIN_Y);
    mainWidget_->setSize(Display::MAIN_WIDTH, Display::MAIN_HEIGHT);
    Input::inst.clearCallbacks();
    mainWidget_->takeInputFocus();
    mainWidget_->setNeedsFullRedraw();
    mainWidget_->setNeedsContentsRedraw();

    setTopTitle(mainWidget_->name());
}

// Header for the Protocols menu: <current name>/<type>
static String protocolsHeader(Protocol* p) {
    if(p == nullptr) return "None";
    String name = p->storageName().empty() ? String("-") : String(p->storageName().c_str());
    return name + "/" + char(p->protocolType());
}

void UI::populateRemoteConfigMenu(Menu* menu) {
    menu->clear();
    menu->setName("Remote Config");
    menu->addEntry("LED Brightness...", [this](Widget*) { showLEDBrightnessDialog(); });
    menu->addEntry("Joystick Deadband...", [this](Widget*) { showJoyDeadbandDialog(); });
}

// Variables (parameters) of other nodes: node -> group -> variable. Nodes are the paired nodes of the current
// and the interremote protocol, without duplicates, receivers first.
void UI::populateVariablesMenu(Menu* menu) {
    menu->clear();
    menu->setName("Variables");

    std::vector<std::pair<Protocol*, NodeDescription>> nodes;
    for(Protocol* p: {RemoteSubsys::inst.currentProtocol(), RemoteSubsys::inst.interremoteProtocol()}) {
        if(p == nullptr) continue;
        for(auto& n: p->pairedNodes()) {
            bool dup = false;
            for(auto& o: nodes) if(o.second.addr == n.addr) { dup = true; break; }
            if(!dup) nodes.push_back({p, n});
        }
    }
    std::stable_sort(nodes.begin(), nodes.end(), [](const std::pair<Protocol*, NodeDescription>& a,
                                                    const std::pair<Protocol*, NodeDescription>& b) {
        return a.second.isReceiver && !b.second.isReceiver;
    });
    for(auto& pn: nodes) {
        Protocol* proto = pn.first;
        NodeDescription n = pn.second;
        menu->addSubmenu(String(n.name), [proto, n](Menu* m) { UI::ui.populateNodeVariablesMenu(m, proto, n); });
    }
}

// Retrieves the node's parameters over the network every time the menu is entered.
void UI::populateNodeVariablesMenu(Menu* menu, Protocol* proto, const NodeDescription& n) {
    menu->clear();
    menu->setName(String(n.name));
    showMessage("Retrieving...");
    bb::Runloop::runloop.excuseOverrun();
    if(!proto->retrieveParameters(n)) {
        showMessage("Retrieving failed", 2000, Display::LIGHTRED1);
        return;
    }
    const auto& groups = proto->remoteParameters(n.addr);
    for(uint8_t gi=0; gi<groups.size(); gi++) {
        menu->addSubmenu(String(groups[gi].name.c_str()), [proto, n, gi](Menu* m) {
            UI::ui.populateVariableGroupMenu(m, proto, n, gi);
        });
    }
    if(groups.empty()) menu->addEntry("No variables", [](Widget*) {});
}

static String remoteValueString(const RemoteParameter& p) {
    char buf[24];
    switch(p.type) {
    case bb::rmt::Parameter::TYPE_BOOL: return p.value.i ? "On" : "Off";
    case bb::rmt::Parameter::TYPE_FLOAT: snprintf(buf, sizeof(buf), "%g", p.value.f); return buf;
    case bb::rmt::Parameter::TYPE_STRING: return p.secret ? String("****") : String(("\"" + p.stringValue + "\"").c_str());
    default: snprintf(buf, sizeof(buf), "%ld", (long)p.value.i); return buf;
    }
}

// One entry per variable, "name=value", from the cache filled when the node menu was entered.
void UI::populateVariableGroupMenu(Menu* menu, Protocol* proto, const NodeDescription& n, uint8_t group) {
    menu->clear();
    const auto& groups = proto->remoteParameters(n.addr);
    if(group >= groups.size()) return;
    const RemoteParameterGroup& g = groups[group];
    menu->setName(String(g.name.c_str()));
    for(uint8_t pi=0; pi<g.parameters.size(); pi++) {
        const RemoteParameter& p = g.parameters[pi];
        menu->addEntry(String(p.name.c_str()) + "=" + remoteValueString(p), [this, menu, proto, n, group, pi](Widget*) {
            editRemoteVariable(menu, proto, n, group, pi);
        });
    }
}

// Edit dialog for one variable. OK sets it on the node and asks the node to save (user interfaces save on OK),
// then shows the group again with the values read back from the node.
void UI::editRemoteVariable(Menu* groupMenu, Protocol* proto, const NodeDescription& n, uint8_t group, uint8_t index) {
    const auto& groups = proto->remoteParameters(n.addr);
    if(group >= groups.size() || index >= groups[group].parameters.size()) return;
    RemoteParameter p = groups[group].parameters[index];   // copy: the cache may be refreshed below

    if(p.readOnly) { showMessage(String(p.name.c_str()) + " is read-only", 2000); return; }
    if(p.type == bb::rmt::Parameter::TYPE_STRING) { showMessage("Edit strings on the console", 2000); return; }

    using bb::rmt::Parameter;
    paramEditDialog_->setup(String(p.name.c_str()), p.type, p.asDouble(),
                            p.hasMin, Parameter::toDouble(p.type, p.min), p.hasMax, Parameter::toDouble(p.type, p.max),
                            Parameter::toDouble(p.type, p.step));
    paramEditDialog_->setOKCallback([this, groupMenu, proto, n, group, index](double value) {
        showMessage("Setting...");
        bb::Runloop::runloop.excuseOverrun();
        if(!proto->setRemoteParameter(n, group, index, value)) {
            showMessage("Setting failed", 2000, Display::LIGHTRED1);
        } else if(!proto->saveRemoteParameters(n)) {
            showMessage("Saving failed", 2000, Display::LIGHTRED1);
        } else {
            showMessage("Saved", 1000, Display::LIGHTGREEN1);
        }
        proto->retrieveParameterValues(n);
        groupMenu->enter();   // repopulate from the refreshed cache
    });
    showDialog(paramEditDialog_.get());
}

// Per node: Unpair... (from every protocol the node is paired in, after asking).
void UI::populateNodeMenu(Menu* menu, const NodeDescription& n) {
    menu->clear();
    menu->setName(String(n.name));
    menu->addEntry("Unpair...", [this, menu, n](Widget*) {
        showConfirmDialog(String("Unpair ") + String(n.name) + "?", "Yes", "No", [this, menu, n](bool yes) {
            if(!yes) return;
            bool ok = false;
            for(Protocol* p: {RemoteSubsys::inst.currentProtocol(), RemoteSubsys::inst.interremoteProtocol()}) {
                if(p != nullptr && p->isPaired(n.addr) && p->unpairFrom(n)) ok = true;
            }
            if(!ok) { showMessage("Unpairing failed", 2000, Display::LIGHTRED1); return; }
            if(RemoteSubsys::inst.store() == false || ProtocolFactory::commit() == false) {
                showMessage("Storing failed", 2000, Display::LIGHTRED1);
            } else {
                showMessage("Unpaired", 2000, Display::LIGHTGREEN1);
            }
            menu->back();   // repopulates the network menu without this node
        });
    });
}

// All paired nodes of the current and the interremote protocol, without duplicates,
// receivers first, then transmitters, then configurators.
void UI::populateNetworkMenu(Menu* menu) {
    menu->clear();
    menu->setName("Network");

    std::vector<NodeDescription> nodes;
    for(Protocol* p: {RemoteSubsys::inst.currentProtocol(), RemoteSubsys::inst.interremoteProtocol()}) {
        if(p == nullptr) continue;
        for(auto& n: p->pairedNodes()) {
            bool dup = false;
            for(auto& o: nodes) if(o.addr == n.addr) { dup = true; break; }
            if(!dup) nodes.push_back(n);
        }
    }
    auto rank = [](const NodeDescription& n) { return n.isReceiver ? 0 : n.isTransmitter ? 1 : n.isConfigurator ? 2 : 3; };
    std::stable_sort(nodes.begin(), nodes.end(), [rank](const NodeDescription& a, const NodeDescription& b) { return rank(a) < rank(b); });

    for(auto& n: nodes) {
        String kind = n.isReceiver ? "R" : n.isTransmitter ? "T" : n.isConfigurator ? "C" : "?";
        menu->addSubmenu(kind + " " + String(n.name), [n](Menu* m) { UI::ui.populateNodeMenu(m, n); });
    }

    menu->addSubmenu("Pair remote...", [](Menu* m){ UI::ui.populatePairRemoteMenu(m); });
    menu->addSubmenu("Pair droid...", [](Menu* m){ UI::ui.populatePairDroidMenu(m); });

    // Channel...: the links that can change channels. One: straight to its dialog; two: pick the link first.
    Protocol* cur = RemoteSubsys::inst.currentProtocol();
    Protocol* inter = RemoteSubsys::inst.interremoteProtocol();
    std::vector<std::pair<Protocol*, String>> links;
    if(cur != nullptr && cur == inter) links.push_back({cur, "All"});
    else {
        if(cur != nullptr) links.push_back({cur, "Droids"});
        if(inter != nullptr) links.push_back({inter, "Remotes"});
    }
    std::vector<std::pair<Protocol*, String>> capable;
    for(auto& l: links) if(l.first->supportsChannelChange()) capable.push_back(l);
    if(capable.size() == 1) {
        auto l = capable[0];
        menu->addEntry("Channel...", [this, l](Widget*) { showChannelDialog(l.first, l.second); });
    } else if(capable.size() > 1) {
        menu->addSubmenu("Channel...", [this, capable](Menu* m) {
            m->clear();
            m->setName("Channel");
            for(auto& l: capable) {
                String entry = l.second + " ch" + String(l.first->currentChannel());
                m->addEntry(entry, [this, l](Widget*) { showChannelDialog(l.first, l.second); });
            }
        });
    } else {
        menu->addEntry("Channel...", [this](Widget*) { showMessage("No channel change on these links", 2000); });
    }
}

void UI::showChannelDialog(Protocol* proto, const String& linkName) {
    channelDialog_->setup(proto, linkName);
    showDialog(channelDialog_.get());
}

// Button Mode: the left remote's buttons, and on the left remote also the right remote's (stored here, sent there).
void UI::populateButtonModeMenu(Menu* menu) {
    menu->clear();
    menu->setName("Button Mode");
    menu->addSubmenu("Left remote...", [this](Menu* m) { populateButtonList(m, false); });
    menu->addSubmenu("Right remote...", [this](Menu* m) { populateButtonList(m, true); });
}

// Function buttons; the icon shows each one's mode and whether it does incremental rotation or translation.
// Left: parameter group "remote" (btnNMode, incrRotBtn, incrPosBtn); right: the same names in "rightbtn",
// sent to the right remote. Saved on OK.
void UI::populateButtonList(Menu* menu, bool right) {
    menu->clear();
    menu->setName(right ? "Right Buttons" : "Left Buttons");
    static const struct { Input::Button btn; const char* name; } BUTTONS[] = {
        {Input::BUTTON_1, "Button 1"}, {Input::BUTTON_2, "Button 2"}, {Input::BUTTON_3, "Button 3"},
        {Input::BUTTON_4, "Button 4"}, {Input::BUTTON_JOY, "Joy Btn"},
    };
    auto modeOf = [right](Input::Button b) { return right ? RemoteSubsys::inst.rightButtonMode(b) : Input::inst.buttonMode(b); };
    auto fnOf = [right](Input::Button b) { return right ? RemoteSubsys::inst.rightButtonFunction(b) : RemoteSubsys::inst.buttonFunction(b); };
    for(auto& b: BUTTONS) {
        Input::Button btn = b.btn;
        String name = b.name;
        bool toggle = modeOf(btn) == Input::BUTTON_MODE_TOGGLE;
        RemoteSubsys::ButtonFunction fn = fnOf(btn);
        menu->addEntry(name, [this, menu, btn, name, right, modeOf, fnOf](Widget*) {
            buttonModeDialog_->setup(name, fnOf(btn), modeOf(btn));
            buttonModeDialog_->setOKCallback([this, menu, btn, right](RemoteSubsys::ButtonFunction fn, Input::ButtonMode mode) {
                // Each function is on at most one button: checking it here moves it from any other button.
                bool ok = right ? RemoteSubsys::inst.setRightButtonFunction(btn, mode, fn)
                                : RemoteSubsys::inst.setButtonFunction(btn, mode, fn);
                if(!ok) showMessage("Storing failed", 2000, Display::LIGHTRED1);
                menu->enter();   // repopulate, so the icons are current
            });
            showDialog(buttonModeDialog_.get());
        }, false, Icons::buttonIcon(toggle, fn == RemoteSubsys::FUNCTION_INC_ROT, fn == RemoteSubsys::FUNCTION_INC_POS));
    }
}

void UI::populateProtocolsMenu(Menu* menu) {
    menu->clear();
    Protocol* current = RemoteSubsys::inst.currentProtocol();
    menu->setName(protocolsHeader(current));
    if(current == nullptr) return;

    menu->addEntry("Info...", [this](Widget*){
        char buf[255];
        unsigned int cpR = 0, cpT = 0, cpC = 0, ipR = 0, ipT = 0, ipC = 0;
        Protocol *current, *inter;
        current = RemoteSubsys::inst.currentProtocol();
        inter = RemoteSubsys::inst.interremoteProtocol();
        for(auto& n: current->pairedNodes()) {
            if(n.isReceiver) cpR++;
            if(n.isConfigurator) cpC++;
            if(n.isTransmitter) cpT++;
        }
        ipR = ipC = ipT = 0;
        for(auto& n: inter->pairedNodes()) {
            if(n.isReceiver) ipR++;
            if(n.isConfigurator) ipC++;
            if(n.isTransmitter) ipT++;
        }
        memset(buf, 0, 255);
        if(current == inter) {
            snprintf(buf, 254, "Cur Proto:\n\"%s\"\nType: %c\nPaired: %d\n%dT, %dR ,%dC", 
                current->storageName().c_str(), 
                current->protocolType(),
                current->pairedNodes().size(),
                cpT, cpR, cpC);
        } else {
            snprintf(buf, 254, "Cur Proto:\n\"%s\"\nType: %c\nPaired: %d\n%dTX,%dRX,%dCF\n\nInt Proto:\n\"%s\"\nType:%c\nPaired:%d\n%dT, %dR, %dC", 
                current->storageName().c_str(), 
                current->protocolType(),
                current->pairedNodes().size(),
                cpT, cpR, cpC,
                inter->storageName().c_str(), 
                inter->protocolType(),
                inter->pairedNodes().size(),
                ipT, ipR, ipC);
        }
        showMessage(buf, 5000);
    });

    std::vector<std::string> names = ProtocolFactory::storedProtocolNames();
    shared_ptr<Menu> loadMenu = menu->addSubmenu("Load...");
    for(auto& n: names) {
        if(n != current->storageName()) // can't load current
            loadMenu->addEntry(String(n.c_str()), [menu,n,current](Widget*){
                bb::printf("Load config %s\n", n.c_str());
                UI::ui.showMessage(String("Loading ") + n.c_str() + "...");
                if(RemoteSubsys::inst.loadCurrent(n) == false) {
                    UI::ui.showMessage("Loading failed", 2000, Display::LIGHTRED1);
                    return;
                }
                Protocol *c = RemoteSubsys::inst.currentProtocol();
                menu->setName(protocolsHeader(c));
            }, true);
    }

    menu->addEntry("Save...", [this, current](Widget*){bb::printf("Save config");
        valueDialog_->setTitle("Save as...");
        valueDialog_->setValue(current->storageName().c_str());
        valueDialog_->setMaxLen(10);
        valueDialog_->setCancelCallback([](Dialog* d){UI::ui.hideDialog();});
        valueDialog_->setOKCallback([](Dialog* d){UI::ui.saveCurrentConfigAsCB(d);});
        UI::ui.showDialog(valueDialog_.get());
    });

    shared_ptr<Menu> newMenu = menu->addSubmenu("New...");
    newMenu->addEntry("Monaco/XBee", [menu](Widget* w){
        bb::printf("New Monaco/XBee config\n"); 
        Protocol *p = RemoteSubsys::inst.createProtocol(ProtocolType::MONACO_XBEE);
        if(p != nullptr) {
            UI::ui.showMessage("Created Monaco/XBee protocol", 2000, Display::LIGHTGREEN1);
            menu->setName(protocolsHeader(p));
        } else {
            UI::ui.showMessage("Failed to create Monaco/XBee protocol", 2000, Display::LIGHTRED1);
        }
    }, true);
    newMenu->addEntry("Monaco/ESPnow", [menu](Widget* w){
        bb::printf("New Monaco/ESPnow config\n");
        Protocol *p = RemoteSubsys::inst.createProtocol(ProtocolType::MONACO_ESPNOW);
        if(p != nullptr) {
            UI::ui.showMessage("Created Monaco/ESPNow protocol", 2000, Display::LIGHTGREEN1);
            menu->setName(protocolsHeader(p));
        } else {
            UI::ui.showMessage("Failed to create Monaco/ESPNow protocol", 2000, Display::LIGHTRED1);
        }
    }, true);
    newMenu->addEntry("Monaco/UDP", [menu](Widget* w){
        bb::printf("New Monaco/UDP config\n");
        Protocol *p = RemoteSubsys::inst.createProtocol(ProtocolType::MONACO_UDP);
        if(p != nullptr) {
            UI::ui.showMessage("Created Monaco/UDP protocol", 2000, Display::LIGHTGREEN1);
            menu->setName(protocolsHeader(p));
        } else {
            UI::ui.showMessage("Failed to create Monaco/UDP protocol", 2000, Display::LIGHTRED1);
        }
    }, true);
    newMenu->addEntry("DroidDepot", [menu](Widget* w){bb::printf("New DroidDepot config\n");
        Protocol *p = RemoteSubsys::inst.createProtocol(ProtocolType::DROIDDEPOT_BLE);
        if(p != nullptr) {
            UI::ui.showMessage("Created DroidDepot protocol", 2000, Display::LIGHTGREEN1);
            menu->setName(protocolsHeader(p));
        } else {
            UI::ui.showMessage("Failed to create DroidDepot protocol", 2000, Display::LIGHTRED1);
        }
    }, true);
    newMenu->addEntry("Sphero", [menu](Widget* w){bb::printf("New Sphero config\n");
        Protocol *p = RemoteSubsys::inst.createProtocol(ProtocolType::SPHERO_BLE);
        if(p != nullptr) {
            UI::ui.showMessage("Created Sphero protocol", 2000, Display::LIGHTGREEN1);
            menu->setName(protocolsHeader(p));
        } else {
            UI::ui.showMessage("Failed to create Sphero protocol", 2000, Display::LIGHTRED1);
        }
    }, true);

    shared_ptr<Menu> deleteMenu = menu->addSubmenu("Delete...");
    for(auto& n: names) {
        if(n != current->storageName() && n != RemoteSubsys::INTERREMOTE_PROTOCOL_NAME) // can't delete current or "default"
            deleteMenu->addEntry(String(n.c_str()), [menu,n](Widget*){
                bb::printf("Delete config %s", n.c_str());
                if(ProtocolFactory::eraseProtocol(n.c_str()) == false) {
                    UI::ui.showMessage("Delete failed", 2000, Display::LIGHTRED1);
                    return;
                }
                if(ProtocolFactory::commit() == false) {
                    UI::ui.showMessage("Delete failed", 2000, Display::LIGHTRED1);
                    return;
                }
                    
                UI::ui.showMessage("Deleted", 2000, Display::LIGHTGREEN1);
            }, true);
    }

}

  
void UI::populatePairDroidMenu(Menu* menu) {
    showMessage("Please wait");
    
    menu->clear();
    Protocol* current = RemoteSubsys::inst.currentProtocol();
    if(current == nullptr) {
        menu->setName("Cur:None");
        return;
    }
  
    if(current->discoverNodes() == false) {
      return;
    }

    int num;
    for(num=0; num<current->numDiscoveredNodes(); num++) {
        const NodeDescription& n = current->discoveredNode(num);
        if(!n.isReceiver) continue;
        if(current->isPaired(n.addr)) {
            menu->addEntry(String("*")+n.name, [](Widget* w){ UI::ui.showMessage("Already paired", 2000); }, true);
        } else {
            menu->addEntry(String(n.name), [current,n](Widget* w) { 
                UI::ui.showMessage("Pairing..."); 
                if(current->pairWith(n) == true) {
                    UI::ui.showMessage("Paired", 2000, Display::LIGHTGREEN1); 
                    if(RemoteSubsys::inst.store() == false ||
                        ProtocolFactory::commit() == false) {
                        UI::ui.showMessage("Storing failed", 2000, Display::LIGHTRED1);
                    }
                }
                else UI::ui.showMessage("Pairing failed", 2000, Display::LIGHTRED1);
            }, true);
        }
    }
    menu->setName(String(num) + " Droids");
}
  
void UI::populatePairRemoteMenu(Menu* menu) {
    menu->clear();
    Protocol* inter = RemoteSubsys::inst.interremoteProtocol();
    if(inter == nullptr) {
        menu->setName("NO INTERREMOTE");
        return;
    }
  
    if(inter->discoverNodes() == false) {
      return;
    }

    int num;
    for(num=0; num<inter->numDiscoveredNodes(); num++) {
        const NodeDescription& n = inter->discoveredNode(num);
        if(n.isTransmitter == false) continue;
        if(inter->isPaired(n.addr)) {
            menu->addEntry(String("*")+n.name, [](Widget* w){ UI::ui.showMessage("Already paired", 2000); });
        } else {
            menu->addEntry(String(n.name), [n,inter](Widget* w) { 
                UI::ui.showMessage("Pairing..."); 
                if(inter->pairWith(n) == true) {
                    UI::ui.showMessage("Paired", 2000, Display::LIGHTGREEN1); 
                    if(RemoteSubsys::inst.store() == false ||
                        ProtocolFactory::commit() == false) {
                        UI::ui.showMessage("Storing failed", 2000, Display::LIGHTRED1);
                    }
                }
                else UI::ui.showMessage("Pairing failed", 2000, Display::LIGHTRED1);
            }, true);
        }
    }
    menu->setName(String(num) + " Remotes");
}

void UI::populateMappingMenu(Menu* menu) {
    menu->clear();
    menu->setName("Map/Mix");
    Protocol* current = RemoteSubsys::inst.currentProtocol();
    if(current == nullptr) return;

    for(auto& n: current->pairedNodes()) {
        if(n.isReceiver) {
            std::shared_ptr<Menu> s = menu->addSubmenu(String(n.name), [n](Menu* m){ UI::ui.populateMappingMenu(m, n); });
        }
    }
    menu->addSubmenu("Button Mode...", [](Menu* m){ UI::ui.populateButtonModeMenu(m); });
}

void UI::populateMappingMenu(Menu* menu, const NodeDescription& n) {
    menu->clear();
    menu->setName(std::string(n.name).c_str());

    Protocol* current = RemoteSubsys::inst.currentProtocol();
    if(current == nullptr) return;

    Transmitter* tx = current->transmitter();
    if(tx == nullptr) return;

    bb::printf("Showing mapping menu for %s\n", String(n.name).c_str());

    if(current->receiverSideMixing()) {
        showMessage("Retrieving Inputs...", 0);
        if(current->retrieveInputs(n) == false) {
            showMessage("Failed", 2000, Display::LIGHTRED1);
            return;
        }
    }

    MixManager* mgr = &(current->mixManager(n.addr));
    for(unsigned int i=0; i<current->numInputs(n.addr); i++) {
        String title = current->inputName(n.addr, i).c_str();
        
        if(mgr->hasMixForInput(i)) {
            title = title + "*";
        }

        String inputName = current->inputName(n.addr, i).c_str();
        menu->addEntry(title, [this, menu, current, tx, mgr, i, inputName](Widget* w) {
            mixDiagram_->setup(menu, current, tx, mgr, i, inputName);
            setMainWidget(mixDiagram_.get());
            setTopTitle(inputName);
        });
    }
}

void UI::showMenu(const shared_ptr<Menu>& menu) {
    setMainWidget(menu.get());
    menu->resetCursor();
}
  
void UI::showMain() {
    mainVis_->showFirst();
    setMainWidget(mainVis_.get());
    Input::inst.setConfirmShortPressCallback([this]{UI::ui.showMenu(mainMenu_);});
    Input::inst.setConfirmLongPressCallback([]{UI::ui.toggleLockFaceButtons();});
}

void UI::populateMenus() {
    mainMenu_ = make_shared<Menu>();
    mainMenu_->setName("Main Menu");

    mainMenu_->addSubmenu("Remote Config...", [this](Menu* m) { populateRemoteConfigMenu(m); }, nullptr, &Icons::REMOTE_CONFIG);
    mainMenu_->addSubmenu("Mapping/Mixing...", [this](Menu* m) { populateMappingMenu(m); }, nullptr, &Icons::MIX);
    mainMenu_->addSubmenu("Variables...", [this](Menu* m) { populateVariablesMenu(m); }, nullptr, &Icons::VARIABLES);
    mainMenu_->addSubmenu("Node Network...", [this](Menu* m) { populateNetworkMenu(m); }, nullptr, &Icons::NETWORK);
    mainMenu_->addSubmenu("Protocols...", [this](Menu* m) { populateProtocolsMenu(m); }, nullptr, &Icons::PROTOCOLS);

#if 0
    mainMenu_.setName("Main Menu");

    pairMenu_.setName("Pair");
    leftRemoteMenu_.setName("Left Remote");
    rightRemoteMenu_.setName("Right Remote");
    bothRemotesMenu_.setName("Both Remotes");
    droidMenu_.setName("Droid");
    
    mainMenu_.clear();
    mainMenu_.addEntry("Config...", [=]() {showMenu(&configMenu_);});
#if 0
    if(!RRemote::remote.droidAddress().isZero()) mainMenu_.addEntry("Droid...", [=]() { showMenu(&droidMenu_); });
    mainMenu_.addEntry("Left Remote...", [=]() { showMenu(&leftRemoteMenu_); });
    if(!RRemote::remote.otherRemoteAddress().isZero()) mainMenu_.addEntry("Right Remote...", [=]() { showMenu(&rightRemoteMenu_); });
    mainMenu_.addEntry("Both Remotes...", [=](){showMenu(&bothRemotesMenu_);});
    mainMenu_.addEntry("Pair...", [=]() { showMenu(&pairMenu_); });
#endif
    mainMenu_.addEntry("<--", [=]() { showMain(); });

    configMenu_.clear();
    configMenu_.setName("Config");
    for(auto& n: ProtocolFactory::storedProtocolNames()) {
        if(n=="inter") 
            configMenu_.addEntry("D-O", [=]() {RemoteSubsys::inst.loadCurrent(n);});
        else
            configMenu_.addEntry(String(n.c_str()), [=]() {RemoteSubsys::inst.loadCurrent(n);});
    }
    configMenu_.addEntry("<--", [=]() { showMenu(&mainMenu_); });

    pairMenu_.clear();
    pairMenu_.addEntry("Right Remote...", [=]() { showPairRemoteMenu(); });
    pairMenu_.addEntry("Droid...", [=]() { showPairDroidMenu(); });
    pairMenu_.addEntry("<--", [=]() { showMenu(&mainMenu_); });

    droidMenu_.clear();
    droidMenu_.addEntry("<--", [=]() {showMenu(&mainMenu_);});

    lRIncrRotMenu_.clear();
    lRIncrRotMenu_.setName("Incr Rotation");
    lRIncrRotMenu_.addEntry("Disable", [=]{setIncrRotButtonCB(Input::BUTTON_NONE, true);showMain();}, Input::BUTTON_NONE);
    lRIncrRotMenu_.addEntry("Button 1", [=]{setIncrRotButtonCB(Input::BUTTON_1, true);showMain();}, Input::BUTTON_1);
    lRIncrRotMenu_.addEntry("Button 2", [=]{setIncrRotButtonCB(Input::BUTTON_2, true);showMain();}, Input::BUTTON_2);
    lRIncrRotMenu_.addEntry("Button 3", [=]{setIncrRotButtonCB(Input::BUTTON_3, true);showMain();}, Input::BUTTON_3);
    lRIncrRotMenu_.addEntry("Button 4", [=]{setIncrRotButtonCB(Input::BUTTON_4, true);showMain();}, Input::BUTTON_4);
    lRIncrRotMenu_.addEntry("<--", [=]{showMenu(&leftRemoteMenu_);});
    lRIncrRotMenu_.highlightWidgetsWithTag(RRemote::remote.incrRotButton(PACKET_SOURCE_LEFT_REMOTE));

    rRIncrRotMenu_.clear();
    rRIncrRotMenu_.setName("Incr Rotation");
    rRIncrRotMenu_.addEntry("Disable", [=]{setIncrRotButtonCB(Input::BUTTON_NONE, false);showMain();}, Input::BUTTON_NONE);
    rRIncrRotMenu_.addEntry("Button 1", [=]{setIncrRotButtonCB(Input::BUTTON_1, false);showMain();}, Input::BUTTON_1);
    rRIncrRotMenu_.addEntry("Button 2", [=]{setIncrRotButtonCB(Input::BUTTON_2, false);showMain();}, Input::BUTTON_2);
    rRIncrRotMenu_.addEntry("Button 3", [=]{setIncrRotButtonCB(Input::BUTTON_3, false);showMain();}, Input::BUTTON_3);
    rRIncrRotMenu_.addEntry("Button 4", [=]{setIncrRotButtonCB(Input::BUTTON_4, false);showMain();}, Input::BUTTON_4);
    rRIncrRotMenu_.addEntry("<--", [=]{showMenu(&rightRemoteMenu_);});
    rRIncrRotMenu_.highlightWidgetsWithTag(RRemote::remote.incrRotButton(PACKET_SOURCE_RIGHT_REMOTE));

    leftRemoteMenu_.clear();
    leftRemoteMenu_.addEntry("Incr Rot...", [=]{showMenu(&lRIncrRotMenu_);});
    leftRemoteMenu_.addEntry("Calib Joystick", [=]{RRemote::remote.startCalibration();});
    leftRemoteMenu_.addEntry("Set Primary", [=]{RRemote::remote.setLeftIsPrimary(true);showMain();}, 
                             (RRemote::remote.primary() == PACKET_SOURCE_LEFT_REMOTE)?1:0);
    leftRemoteMenu_.addEntry("Factory Reset", [=]{RRemote::remote.factoryReset();});
    leftRemoteMenu_.addEntry("<--", [=]() {showMenu(&mainMenu_);});
    leftRemoteMenu_.highlightWidgetsWithTag(1);

    rightRemoteMenu_.clear();
    rightRemoteMenu_.addEntry("Incr Rot...", [=]{showMenu(&rRIncrRotMenu_);});
    rightRemoteMenu_.addEntry("Calib Joystick", [=]{RRemote::remote.sendStartCalibration();});
    rightRemoteMenu_.addEntry("Set Primary", [=]{RRemote::remote.setLeftIsPrimary(false);showMain();}, 
                              (RRemote::remote.primary() == PACKET_SOURCE_LEFT_REMOTE)?0:1);
    rightRemoteMenu_.addEntry("Factory Reset", [=]() {RRemote::remote.sendFactoryReset();});
    rightRemoteMenu_.addEntry("<--", [=]() {showMenu(&mainMenu_);});
    rightRemoteMenu_.highlightWidgetsWithTag(1);

    bothRemotesMenu_.clear();
    bothRemotesMenu_.addEntry("LED Level", [=]{showLEDBrightnessDialog();});
    bothRemotesMenu_.addEntry("Joy Deadband", [=]{showJoyDeadbandDialog();});
    bothRemotesMenu_.addEntry("Send Repeats", [=]{showSendRepeatsDialog();});
    bothRemotesMenu_.addEntry("<--", [=]() {showMenu(&mainMenu_);});
#endif
}

void UI::drawGUI(int part) {
    // part 0..3 draws a quarter (one per runloop cycle, so a single cycle doesn't carry the whole screen over
    // the display UART); -1 draws everything.
    if(part < 0 || part == 1) {
        if(Input::inst.faceButtonsLocked()) {
            lockedLabel_->draw();
        } else {
            topLabel_->draw();
        }
        battery_->setLevel(Input::inst.battery);
        battery_->draw();
        droidSignal_->draw();   // the two signal bars in different cycles: a bar change is ~5 display commands
    }
    if(part < 0 || part == 2) {
        bottomLabel_->draw();
        if(RemoteSubsys::inst.currentProtocol() != nullptr) protocolIcon_->setType(RemoteSubsys::inst.currentProtocol()->protocolType());
        protocolIcon_->draw();
    }
    if(part < 0 || part == 3) {
        rightSignal_->draw();
    }
    if(part < 0 || part == 0) {
        if(dialog_ != nullptr) dialog_->draw();
        else if(mainWidget_ != NULL) mainWidget_->draw();
    }
    needsScreensaverRedraw_ = true;
}

void UI::drawScreensaver() {
    if(needsScreensaverRedraw_) {
        Display::display.rect(0, 0, Display::DISPLAY_WIDTH, Display::DISPLAY_HEIGHT, Display::BLACK, true);
        topLabel_->setNeedsFullRedraw();
        battery_->setNeedsFullRedraw();
        bottomLabel_->setNeedsFullRedraw();
        protocolIcon_->setNeedsFullRedraw();
        rightSignal_->setNeedsFullRedraw();
        droidSignal_->setNeedsFullRedraw();
        if(dialog_ != nullptr) dialog_->setNeedsFullRedraw();
        if(mainWidget_ != nullptr) mainWidget_->setNeedsFullRedraw();
        needsScreensaverRedraw_ = false;
    }
}

void UI::setTopTitle(const String& title) {
    if(topLabel_ != nullptr){
        topLabel_->setTitle(title);
    } else {
        bb::printf("top label is NULL\n");
    }
}  

void UI::saveCurrentConfigAsCB(Dialog* dialog) {
    String name = dialog->valueString();
    name.trim();
    if(name.length() == 0) {
        showMessage("Invalid name", 2000, Display::LIGHTRED1);
        return;
    }
    bb::printf("Saving current config as \"%s\"\n", name.c_str());
    RemoteSubsys::inst.storeCurrent(name.c_str());
    if(ProtocolFactory::commit() == false) {
        showMessage("Storing failed", 2000, Display::LIGHTRED1);
    } else {
        showMessage("Config saved", 2000, Display::LIGHTGREEN1);
    }
}


void UI::setIncrRotButtonCB(Input::Button button, bool left) {
    if(left) {
        if(RRemote::remote.incrRotButton(PACKET_SOURCE_LEFT_REMOTE) == button) return;
        Input::inst.setIncrementalRot(button);
        RRemote::remote.setIncrRotButton(PACKET_SOURCE_LEFT_REMOTE, button);
        lRIncrRotMenu_->highlightWidgetsWithTag(button);
        RRemote::remote.storeParams();
    } else {
        Input::Button tempBtn = RRemote::remote.incrRotButton(PACKET_SOURCE_RIGHT_REMOTE);
        if(tempBtn == button) return;
        RRemote::remote.setIncrRotButton(PACKET_SOURCE_RIGHT_REMOTE, button);
        rRIncrRotMenu_->highlightWidgetsWithTag(button);
        if(RRemote::remote.sendConfigToRightRemote() != RES_OK) {
            // couldn't send to right remote -- roll back to old setting
            RRemote::remote.setIncrRotButton(PACKET_SOURCE_RIGHT_REMOTE, tempBtn);
        } else {
            RRemote::remote.storeParams();
        }
    }
    needsMenuRebuild_ = true;
}
       
    
void UI::showMessage(const String& msg, unsigned int delayms, uint8_t color) {
    message_->setTitle(msg);
    message_->setForegroundColor(color);
    message_->setFrameColor(color);
    message_->draw();
    if(delayms != 0) delay(delayms);
    // Long messages grow beyond the main area and cover the top and bottom bars.
    setNeedsFullRedrawAll();
}

void UI::setNeedsFullRedrawAll() {
    topLabel_->setNeedsFullRedraw();
    battery_->setNeedsFullRedraw();
    lockedLabel_->setNeedsFullRedraw();
    bottomLabel_->setNeedsFullRedraw();
    protocolIcon_->setNeedsFullRedraw();
    rightSignal_->setNeedsFullRedraw();
    droidSignal_->setNeedsFullRedraw();
    if(dialog_ != nullptr) dialog_->setNeedsFullRedraw();
    if(mainWidget_ != nullptr) mainWidget_->setNeedsFullRedraw();
}
  
void UI::showDialog(Widget* dialog) {
    if(dialog == nullptr) return;

    dialog_ = dialog;
    dialog_->setNeedsFullRedraw();
    dialog_->takeInputFocus();
}
  
void UI::showMixCurveDialog(const Interpolator& inter, std::function<void(const Interpolator&)> onOK) {
    mixCurveDialog_->setInterpolator(inter);
    mixCurveDialog_->setCancelCallback(nullptr);
    mixCurveDialog_->setOKCallback([onOK](MixCurveDialog* d) { if(onOK) onOK(d->interpolator()); });
    showDialog(mixCurveDialog_.get());
}

void UI::showConfirmDialog(const String& question, const String& yes, const String& no, std::function<void(bool)> cb) {
    confirmDialog_->setQuestion(question);
    confirmDialog_->setAnswers(yes, no);
    confirmDialog_->setCallback(cb);
    showDialog(confirmDialog_.get());
}

void UI::hideDialog() {
    dialog_ = nullptr;
    setNeedsFullRedrawAll();
    if(mainWidget_ != nullptr) mainWidget_->takeInputFocus();
}
  
// A setting both remotes have (Remote Config menu): edit the local parameter, save, and send it to the right
// remote (RemoteSubsys::requestRightSync() -- now, or when it is reachable again).
void UI::editSharedParameter(const char* group, const char* name, const String& title) {
    bb::rmt::Parameter* p = bb::rmt::ParameterRegistry::global().find(group, name);
    if(p == nullptr) { showMessage(String("No ") + group + "." + name, 2000, Display::LIGHTRED1); return; }
    using bb::rmt::Parameter;
    paramEditDialog_->setup(title, p->type(), Parameter::toDouble(p->type(), p->value()),
                            p->hasMin(), Parameter::toDouble(p->type(), p->minValue()),
                            p->hasMax(), Parameter::toDouble(p->type(), p->maxValue()),
                            Parameter::toDouble(p->type(), p->stepValue()));
    paramEditDialog_->setOKCallback([this, p](double value) {
        if(!p->set(value)) { showMessage("Value not accepted", 2000, Display::LIGHTRED1); return; }
        if(!bb::rmt::ParameterRegistry::global().save()) { showMessage("Saving failed", 2000, Display::LIGHTRED1); return; }
        RemoteSubsys::inst.requestRightSync();
        showMessage("Saved", 1000, Display::LIGHTGREEN1);
    });
    showDialog(paramEditDialog_.get());
}

void UI::showLEDBrightnessDialog() { editSharedParameter("display", "ledBrightness", "LED Bright."); }

void UI::showJoyDeadbandDialog() { editSharedParameter("input", "joyDeadband", "Joy Deadband"); }
  
// Send repeats are gone: XBee MAC acknowledgements and retries do that job (BBRemotes TASK-xbee-acks.md).
void UI::showSendRepeatsDialog() { showMessage("Not needed: radio retries", 2000); }

void UI::showCalibration(PacketSource source) {
    switch(source) {
    case PACKET_SOURCE_LEFT_REMOTE:
        mainVis_->showIndex(0);
        remoteVisL_->crosshair()->setMinMax(1024, 4096-1024, 1024, 4096-1024);
        remoteVisL_->crosshair()->showMinMaxRect();
        remoteVisL_->crosshair()->setMinMaxRectColor(Display::RED);
        setTopTitle("Calib L");
        showMain();
        break;
    case PACKET_SOURCE_RIGHT_REMOTE:
        mainVis_->showIndex(1);
        remoteVisR_->crosshair()->setMinMax(1024, 4096-1024, 1024, 4096-1024);
        remoteVisR_->crosshair()->showMinMaxRect();
        remoteVisR_->crosshair()->setMinMaxRectColor(Display::RED);
        setTopTitle("Calib R");
        showMain();
        break;
    default:
        bb::printf("Error: showCalibration() called with argument %d\n", source);
    }
}

void UI::hideCalibration(PacketSource source) {
    switch(source) {
    case PACKET_SOURCE_LEFT_REMOTE:
        remoteVisL_->crosshair()->showMinMaxRect(false);
        break;
    case PACKET_SOURCE_RIGHT_REMOTE:
        remoteVisR_->crosshair()->showMinMaxRect(false);
        break;
    default:
        bb::printf("Error: showCalibration() called with argument %d\n", source);        
    }
}

void UI::setSeqnumState(bb::PacketSource source, bool active) {
    switch(source) {
    case PACKET_SOURCE_DROID: droidSignal_->setActive(active); break;
    case PACKET_SOURCE_LEFT_REMOTE: break;   // no bar for our own link
    case PACKET_SOURCE_RIGHT_REMOTE:
    default: rightSignal_->setActive(active); break;
    }
}

void UI::setNoComm(bb::PacketSource source, bool nocomm) {
    switch(source) {
        case PACKET_SOURCE_DROID:
            if(nocomm) droidSignal_->setNoComm();
            droidVis_->reset();
            break;
        case PACKET_SOURCE_LEFT_REMOTE:
            break;
        case PACKET_SOURCE_RIGHT_REMOTE:
        default:
            if(nocomm) rightSignal_->setNoComm();
            break;
        }
}

void UI::updateLeftSeqnum(uint8_t seqnum) {
    // No bar for our own link any more; the bottom bar shows the protocol instead.
}

UI::LinkStats UI::rightLinkStats(bool reset) {
    LinkStats s = rightStats_;
    if(reset) { rightStats_ = LinkStats(); rightStats_.sinceMs = millis(); }
    return s;
}

void UI::updateRightSeqnum(uint8_t seqnum) {
    unsigned long diff = WRAPPEDDIFF(seqnum, lastRightSeqnum_, 8);
    rightStats_.received++;
    if(diff>1) {
        rightStats_.missed += diff-1;
        missedRight_ += diff-1;
    }
    lastRightSeqnum_ = seqnum;
    reportMissed();
    rightSignal_->packetReceived(seqnum, 8);
}


void UI::visualizeFromTelemetry(Protocol* proto, const NodeAddr& addr, uint8_t seqnum, const Telemetry& telem) {
    // No loss count here: a node numbers all its packets in one sequence, not per recipient, so a droid that
    // also talks to others shows gaps that aren't losses. Several senders: only compare within one.
    if(addr == lastDroidAddr_) droidSignal_->packetReceived(seqnum, 8);
    lastDroidAddr_ = addr;
    lastDroidSeqnum_ = seqnum;

    droidVis_->visualizeFromTelemetry(telem);
}

void UI::reportMissed() {
    if(missedRight_ == 0) return;
    if(millis() - lastMissedReportMs_ < 10000) return;
    lastMissedReportMs_ = millis();
    bb::printf("Right remote: %lu packets missed since the last report (\"rss linkstats\" for details)\n", missedRight_);
    missedRight_ = 0;
}

void UI::toggleLockFaceButtons() {
    bb::printf("toggle lock face buttons\n");
    if(Input::inst.faceButtonsLocked()) {
        bb::printf("Unlocking!\n");
        Input::inst.setFaceButtonsLocked(false);
        topLabel_->setNeedsFullRedraw();
    } else {
        bb::printf("Locking!\n");
        Input::inst.setFaceButtonsLocked(true);
        lockedLabel_->setNeedsFullRedraw();
    }
}