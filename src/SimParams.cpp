#include "SimParams.h"
#include "SimLink.h"
#include <LibBBRemotes.h>

#include <cstdio>
#include <cstring>

using namespace bb::rmt;

namespace simparams {

static std::string droidId;   // registry storage: params_<droid>_<group>.par

static bool writeParams(const std::string& key, const void* data, size_t size) {
    FILE* f = fopen(("params_" + droidId + "_" + key + ".par").c_str(), "wb");
    if(f == nullptr) return false;
    bool ok = fwrite(data, 1, size, f) == size;
    fclose(f);
    return ok;
}

static int readParams(const std::string& key, void* data, size_t maxSize) {
    FILE* f = fopen(("params_" + droidId + "_" + key + ".par").c_str(), "rb");
    if(f == nullptr && droidId == "do") f = fopen(("params_" + key + ".par").c_str(), "rb");   // before plugins
    if(f == nullptr) return -1;
    int n = (int)fread(data, 1, maxSize, f);
    fclose(f);
    return n;
}

void registerDroidParameters(SimLink& link) {
    const BBSimPlugin& api = link.plugin().api();
    droidId = api.id;
    ParameterRegistry& reg = ParameterRegistry::global();
    for(int i = 0; i < api.numParams; i++) {
        const BBSimParam& p = api.params[i];
        if(p.kind != BBSIM_FIRMWARE) continue;
        ParameterGroup& g = reg.group(p.group);
        std::string help = std::string(p.help) + (p.simulated ? "" : " (not simulated)");
        if(p.type == BBSIM_BOOL)
            g.addBool(p.name, [&link, i] { return link.param(i) != 0; }, [&link, i](bool on) { link.setParam(i, on ? 1 : 0); }).help(help);
        else
            g.addFloat(p.name, [&link, i] { return (float)link.param(i); }, [&link, i](float v) { link.setParam(i, v); })
             .range(p.min, p.max).step(p.step).help(help);
    }
    reg.setStorageFunctions(readParams, writeParams);
    reg.load();
}

void resetDroidParameters(SimLink& link) {
    const BBSimPlugin& api = link.plugin().api();
    for(int i = 0; i < api.numParams; i++) if(api.params[i].kind == BBSIM_FIRMWARE) link.setParam(i, api.params[i].def);
}

bool saveDroidParameters() { return ParameterRegistry::global().save(); }

std::string physicsFile(SimLink& link) { return std::string("physics_") + link.plugin().api().id + ".txt"; }

bool loadPhysics(SimLink& link, const std::string& path) {
    const BBSimPlugin& api = link.plugin().api();
    FILE* f = fopen(path.c_str(), "r");
    if(f == nullptr && !strcmp(api.id, "do")) f = fopen("physics.txt", "r");   // before plugins
    if(f == nullptr) return false;
    char line[256];
    while(fgets(line, sizeof line, f)) {
        char key[64];
        double v;
        if(sscanf(line, "%63[^=]=%lf", key, &v) != 2) continue;
        for(int i = 0; i < api.numParams; i++)
            if(api.params[i].kind == BBSIM_PHYSICS && !strcmp(api.params[i].name, key)) link.setParam(i, v);
    }
    fclose(f);
    return true;
}

bool savePhysics(SimLink& link, const std::string& path) {
    const BBSimPlugin& api = link.plugin().api();
    FILE* f = fopen(path.c_str(), "w");
    if(f == nullptr) return false;
    fprintf(f, "# BBRemotes Simulator: physics of the simulated %s (key=value)\n", api.title);
    for(int i = 0; i < api.numParams; i++) {
        const BBSimParam& p = api.params[i];
        if(p.kind != BBSIM_PHYSICS || p.type == BBSIM_CHOICE) continue;   // choices are presets of other values
        fprintf(f, "%s=%.6g\n", p.name, link.param(i));
    }
    return fclose(f) == 0;
}

void resetPhysics(SimLink& link) {
    const BBSimPlugin& api = link.plugin().api();
    for(int i = 0; i < api.numParams; i++)
        if(api.params[i].kind == BBSIM_PHYSICS && api.params[i].type != BBSIM_CHOICE) link.setParam(i, api.params[i].def);
}

} // namespace simparams
