// Helpers for writing a droid plugin (BBSimPlugin.h) in C++: parameter tables with accessors, the terrain
// callback as a simcore::Terrain, small maths.
#pragma once

#include "BBSimPlugin.h"
#include "Terrain.h"

#include <cmath>
#include <cstdio>
#include <functional>
#include <vector>

namespace simcore {

//! A parameter: its description and how to read and write it on an instance
template<class Inst> struct ParamDef {
    BBSimParam info;
    std::function<double(const Inst&)> get;
    std::function<void(Inst&, double)> set;
};

//! The parameter descriptions of a table, as the plugin interface hands them out
template<class Inst> std::vector<BBSimParam> paramInfos(const std::vector<ParamDef<Inst>>& defs) {
    std::vector<BBSimParam> out;
    for(const auto& d: defs) out.push_back(d.info);
    return out;
}

//! The plugin interface's terrain callback as a Terrain
struct CallbackTerrain: Terrain {
    BBSimGradientFn fn = nullptr;
    void* ctx = nullptr;
    void gradientAt(double x, double z, double& gx, double& gz) const override {
        gx = gz = 0;
        if(fn) fn(ctx, x, z, &gx, &gz);
    }
};

inline double wrapPi(double a) { a = fmod(a + M_PI, 2 * M_PI); return a < 0 ? a + M_PI : a - M_PI; }
inline double wrap360(double deg) { return fmod(fmod(deg, 360) + 360, 360); }
inline double clamp1(double v) { return v < -1 ? -1 : v > 1 ? 1 : v; }

//! Formats a readout value
#define BBSIM_FMT(buf, size, ...) snprintf(buf, size, __VA_ARGS__)

} // namespace simcore
