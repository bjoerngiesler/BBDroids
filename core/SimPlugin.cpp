#include "SimPlugin.h"

#include <filesystem>
#include <algorithm>
#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX   // (MinGW's C++ library defines it too)
#endif
#include <windows.h>
#else
#include <dlfcn.h>
#endif

namespace fs = std::filesystem;

namespace simcore {

// The plugins are shared libraries: .dylib, .so or .dll, loaded with dlopen() or LoadLibrary()
#if defined(_WIN32)
static const char* EXT = ".dll";
static void* openLibrary(const fs::path& p) { return (void*)LoadLibraryW(p.wstring().c_str()); }
static void* librarySymbol(void* h, const char* name) { return (void*)GetProcAddress(HMODULE(h), name); }
static void closeLibrary(void* h) { FreeLibrary(HMODULE(h)); }
static std::string libraryError() { return "Windows error " + std::to_string(GetLastError()); }
#else
#if defined(__APPLE__)
static const char* EXT = ".dylib";
#else
static const char* EXT = ".so";
#endif
static void* openLibrary(const fs::path& p) { return dlopen(p.c_str(), RTLD_NOW | RTLD_LOCAL); }
static void* librarySymbol(void* h, const char* name) { return dlsym(h, name); }
static void closeLibrary(void* h) { dlclose(h); }
static std::string libraryError() { const char* e = dlerror(); return e ? e : "?"; }
#endif

static std::vector<fs::path> pluginDirs(const std::string& programPath) {
    std::vector<fs::path> dirs;
    std::error_code ec;
#if defined(_WIN32)
    // argv[0] may lack the .exe, or be found on PATH: ask Windows where the program is
    wchar_t exe[MAX_PATH];
    DWORD n = GetModuleFileNameW(nullptr, exe, MAX_PATH);
    if(n > 0 && n < MAX_PATH) dirs.push_back(fs::path(exe).parent_path() / "droids");
    else
#endif
    if(!programPath.empty()) {
        fs::path p = fs::canonical(fs::absolute(programPath, ec), ec);
        if(!ec) dirs.push_back(p.parent_path() / "droids");
    }
    dirs.push_back(fs::current_path(ec) / "droids");
    return dirs;
}

SimPlugin::~SimPlugin() {
    if(handle_) closeLibrary(handle_);
}

std::unique_ptr<SimPlugin> SimPlugin::load(const std::string& idOrPath, const std::string& programPath, std::string& error) {
    std::string path;
    std::error_code ec;
    if(idOrPath.find_first_of("/\\") != std::string::npos || fs::exists(idOrPath, ec)) path = fs::absolute(idOrPath, ec).string();
    else {
        for(const auto& d: pluginDirs(programPath)) {
            fs::path p = d / (idOrPath + EXT);
            if(fs::exists(p, ec)) { path = p.string(); break; }
        }
        if(path.empty()) { error = "No droid plugin \"" + idOrPath + "\" (looked for " + idOrPath + EXT + " in the droids folder next to the program)"; return nullptr; }
    }
    void* h = openLibrary(fs::path(path));
    if(h == nullptr) { error = "Can't load " + path + ": " + libraryError(); return nullptr; }
    BBSimPluginFn fn = (BBSimPluginFn)librarySymbol(h, "bbsim_plugin");
    if(fn == nullptr) { closeLibrary(h); error = path + " is not a droid plugin (no bbsim_plugin())"; return nullptr; }
    const BBSimPlugin* api = fn();
    if(api == nullptr || api->apiVersion != BBSIM_API_VERSION) {
        closeLibrary(h);
        error = path + ": plugin interface version " + std::to_string(api ? api->apiVersion : -1) + ", this program needs " + std::to_string(BBSIM_API_VERSION);
        return nullptr;
    }
    std::unique_ptr<SimPlugin> p(new SimPlugin);
    p->handle_ = h; p->api_ = api; p->path_ = path;
    return p;
}

std::vector<std::string> SimPlugin::available(const std::string& programPath) {
    std::vector<std::string> ids;
    std::error_code ec;
    for(const auto& d: pluginDirs(programPath)) {
        if(!fs::is_directory(d, ec)) continue;
        for(const auto& e: fs::directory_iterator(d, ec))
            if(e.path().extension() == EXT && std::find(ids.begin(), ids.end(), e.path().stem().string()) == ids.end())
                ids.push_back(e.path().stem().string());
    }
    std::sort(ids.begin(), ids.end());
    return ids;
}

int SimPlugin::paramIndex(const std::string& name) const {
    for(int i = 0; i < api_->numParams; i++) if(name == api_->params[i].name) return i;
    // also "group.name" for firmware parameters
    for(int i = 0; i < api_->numParams; i++) if(name == std::string(api_->params[i].group) + "." + api_->params[i].name) return i;
    return -1;
}

int SimPlugin::channelIndex(const std::string& n) const {
    for(int i = 0; i < api_->numChannels; i++) if(n == channelName(i)) return i;
    return -1;
}

int SimPlugin::inputIndex(const std::string& name) const {
    for(int i = 0; i < api_->numInputs; i++) if(name == api_->inputs[i].name) return i;
    return -1;
}

std::string SimPlugin::channelName(int i) const {
    return std::string(api_->channels[i].group) + "." + api_->channels[i].name;
}

SimInstance::SimInstance(const SimPlugin& plugin): plugin_(plugin) {
    s_ = api().create();
    channels_.resize(api().numChannels);
}

SimInstance::~SimInstance() { api().destroy(s_); }

bool SimInstance::setParam(const std::string& name, double v) {
    int i = plugin_.paramIndex(name);
    if(i < 0) return false;
    setParam(i, v);
    return true;
}

bool SimInstance::param(const std::string& name, double& v) {
    int i = plugin_.paramIndex(name);
    if(i < 0) return false;
    v = param(i);
    return true;
}

const std::vector<double>& SimInstance::channels() {
    api().read_channels(s_, channels_.data());
    return channels_;
}

} // namespace simcore
