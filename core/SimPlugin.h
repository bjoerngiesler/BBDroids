// Loading droid plugins (BBSimPlugin.h) and using them from C++: names instead of indices, an instance that
// cleans up after itself. Used by the simulator, the batch runner and the tuning tools.
#pragma once

#include "BBSimPlugin.h"

#include <memory>
#include <string>
#include <vector>

namespace simcore {

class SimPlugin {
public:
    ~SimPlugin();
    //! Loads a plugin: a path to the library, or an id ("do", "bb8") looked up in the droids folder next to the
    //! program, then in ./droids. Nullptr and a message in `error` if that fails.
    static std::unique_ptr<SimPlugin> load(const std::string& idOrPath, const std::string& programPath, std::string& error);
    //! The ids of the plugins found in the droids folders
    static std::vector<std::string> available(const std::string& programPath);

    const BBSimPlugin& api() const { return *api_; }
    const std::string& path() const { return path_; }

    int paramIndex(const std::string& name) const;     //!< -1 if there is none
    int channelIndex(const std::string& groupDotName) const;
    int inputIndex(const std::string& name) const;
    std::string channelName(int i) const;               //!< "group.name"

private:
    SimPlugin() {}
    void* handle_ = nullptr;
    const BBSimPlugin* api_ = nullptr;
    std::string path_;
};

//! One simulation of a plugin's droid
class SimInstance {
public:
    explicit SimInstance(const SimPlugin& plugin);
    ~SimInstance();
    SimInstance(const SimInstance&) = delete;
    SimInstance& operator=(const SimInstance&) = delete;

    const SimPlugin& plugin() const { return plugin_; }
    BBSimInstance* raw() { return s_; }

    void reset() { api().reset(s_); }
    double param(int i) { return api().get_param(s_, i); }
    void setParam(int i, double v) { api().set_param(s_, i, v); }
    //! By name; false if there is no such parameter
    bool setParam(const std::string& name, double v);
    bool param(const std::string& name, double& v);
    //! The inputs' values (one per input, as the mixes give them)
    void setInputs(const std::vector<double>& v, bool remote) { api().set_inputs(s_, v.data(), remote ? 1 : 0); }
    void setDriveOn(bool on) { api().set_drive_on(s_, on ? 1 : 0); }
    void setTerrain(BBSimGradientFn fn, void* ctx) { api().set_terrain(s_, fn, ctx); }
    void advance(double dt) { api().advance(s_, dt); }
    BBSimState state() { BBSimState st{}; api().get_state(s_, &st); return st; }
    //! All channels, in the plugin's order
    const std::vector<double>& channels();
    double channel(int i) { return channels()[i]; }

private:
    const BBSimPlugin& api() const { return plugin_.api(); }
    const SimPlugin& plugin_;
    BBSimInstance* s_ = nullptr;
    std::vector<double> channels_;
};

} // namespace simcore
