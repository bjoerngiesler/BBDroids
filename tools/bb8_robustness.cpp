// BB-8 roll stability sweep (BBDroids Arduino/BB8Droid/sim/README.md, section 3.7), on the BB-8 plugin: speeds x
// mass variants x disturbances, for a few parameter sets. A case fails if the droid swings up or tips: roll servo
// load > 80 % or |lean| > 25 degrees at any time. A port of reference/bb8_robustness.js -- the same output, so
// `make check` compares the two -- and an example of using a droid plugin for tuning: parameters and inputs by
// name, channels as the droid sends them, all cores at once.
//   bb8_robustness [plugin]      (default: bb8 from the droids folder)
#include "SimPlugin.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <string>
#include <thread>
#include <vector>

using namespace simcore;

struct Setting { std::string name; double value; };
using Settings = std::vector<Setting>;

// The browser simulation's defaults where they differ from the firmware's (the plugin starts with the firmware's)
static const Settings BROWSER = {{"drive_accel_max", 1800}, {"drive_decel_max", 4500}, {"roll_shaper_t", 2.0}};

struct Result { bool bad; double maxLean, maxLoad; };

// Drive at stick `vel` for 10 s, then stop. From t = 4 s: head and/or roll stick fully to one side for 3 s, then
// to the other side for 3 s. headAmp in servo degrees, rollAmp in stick units (0.5 = +-10 deg lean).
static Result run(const SimPlugin& plugin, const Settings& settings, double vel, double headAmp, double rollAmp) {
    SimInstance s(plugin);
    for(const auto& x: settings)
        if(!s.setParam(x.name, x.value)) { fprintf(stderr, "No parameter %s\n", x.name.c_str()); exit(2); }
    s.reset();
    int iVel = plugin.inputIndex("vel"), iTurn = plugin.inputIndex("turn"), iHeadR = plugin.inputIndex("headR");
    int cLean = plugin.channelIndex("base.roll"), cLoad = plugin.channelIndex("body.roll_load");
    std::vector<double> in(plugin.api().numInputs, 0);
    double maxLoad = 0, maxLean = 0;
    for(int i = 0; i < 1800; i++) {
        double t = i * 0.01;
        double side = (t >= 4 && t < 7) ? 1 : (t >= 7 && t < 10) ? -1 : 0;
        in[iVel] = t < 10 ? vel : 0;
        in[iHeadR] = -side * headAmp / 180;   // the plugin takes the remote's value: -1..1 = 180..-180 servo degrees
        in[iTurn] = side * rollAmp;
        s.setInputs(in, true);
        s.advance(0.01);
        const std::vector<double>& ch = s.channels();
        maxLean = std::max(maxLean, fabs(ch[cLean] * 180 / M_PI));
        maxLoad = std::max(maxLoad, ch[cLoad] / 100);
    }
    return {maxLoad > 0.8 || maxLean > 25, maxLean, maxLoad * 100};
}

static std::string num(double v) { char b[32]; snprintf(b, sizeof b, "%g", v); return b; }

int main(int argc, char** argv) {
    std::string err;
    auto plugin = SimPlugin::load(argc > 1 ? argv[1] : "bb8", argv[0], err);
    if(!plugin) { fprintf(stderr, "%s\n", err.c_str()); return 1; }

    std::vector<Settings> variants = {{}};
    std::vector<std::string> variantNames = {"{}"};
    for(double mp: {4, 5}) for(double l: {0.145, 0.165}) for(double mh: {0.7, 1.3}) {
        variants.push_back({{"mp", mp}, {"l", l}, {"mh", mh}});
        variantNames.push_back("{\"mp\":" + num(mp) + ",\"l\":" + num(l) + ",\"mh\":" + num(mh) + "}");
    }
    // [head swing in servo degrees, roll stick swing (0.5 = +-10 deg lean)]
    const double scenarios[][2] = {{20, 0}, {10, 0}, {5, 0}, {0, 0.25}, {0, 0.5}, {20, 0.25}};
    const double speeds[] = {0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0};   // stick; 1.0 is about 2.5 m/s

    const std::vector<std::pair<std::string, Settings>> sets = {
        {"body_roll_accel 30, no kd scheduling (before)", {{"body_roll_accel", 30}, {"roll_kd_speed", 0}}},
        {"body_roll_accel 30 + roll_kd_speed 1000", {{"body_roll_accel", 30}}},
        {"body_roll_accel 60, no kd scheduling", {{"roll_kd_speed", 0}}},
        {"new defaults (60 + roll_kd_speed 1000)", {}},
        {"new defaults, drive_speed_max 3000", {{"drive_speed_max", 3000}}},
        {"new defaults, 1 kg head estimate", {{"mh", 1.0}, {"L", 0.32}, {"fa_dome_roll_wt", -0.46}, {"fa_dome_pitch_wt", -0.85}}},
    };
    unsigned nThreads = std::max(1u, std::thread::hardware_concurrency());
    for(const auto& set: sets) {
        // all cases of this set, in the order the JavaScript version runs them
        struct Case { double vel; size_t variant; int scenario; Result r; };
        std::vector<Case> cases;
        for(double vel: speeds) for(size_t v = 0; v < variants.size(); v++) for(int k = 0; k < 6; k++) cases.push_back({vel, v, k, {}});
        std::atomic<size_t> next{0};
        std::vector<std::thread> workers;
        for(unsigned w = 0; w < nThreads; w++) workers.emplace_back([&] {
            for(size_t i; (i = next++) < cases.size();) {
                Case& c = cases[i];
                Settings s = BROWSER;
                for(const auto& x: variants[c.variant]) s.push_back(x);
                for(const auto& x: set.second) s.push_back(x);
                c.r = run(*plugin, s, c.vel, scenarios[c.scenario][0], scenarios[c.scenario][1]);
            }
        });
        for(auto& w: workers) w.join();
        std::vector<std::string> fails;
        double wl = 0, wL = 0;
        for(const auto& c: cases) {
            wl = std::max(wl, c.r.maxLoad); wL = std::max(wL, c.r.maxLean);
            if(c.r.bad) {
                char b[200];
                snprintf(b, sizeof b, "stick %s %s head %s roll %s: lean %.0f deg, load %.0f%%", num(c.vel).c_str(), variantNames[c.variant].c_str(),
                         num(scenarios[c.scenario][0]).c_str(), num(scenarios[c.scenario][1]).c_str(), c.r.maxLean, c.r.maxLoad);
                fails.push_back(b);
            }
        }
        printf("%-48s failed %zu/%zu, worst lean %.1f deg, worst load %.0f%%", set.first.c_str(), fails.size(), cases.size(), wL, wl);
        for(size_t i = 0; i < fails.size() && i < 3; i++) printf("\n    e.g. %s", fails[i].c_str());
        printf("\n");
    }
    return 0;
}
