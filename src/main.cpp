/*
  BBRemotes Simulator -- a simulated D-O that remotes pair with like with the real droid: a Monaco receiver with
  D-O's inputs and default mixes, driving a port of the browser simulation's physics and firmware replica
  (DOSim), drawn with the Transmitter's 3D view. No SimBridge and no browser in between; the simulation runs on
  its own thread in real time, independent of the drawing.

    bbr_simulator [transport options] [--name <name>] [--model <file> [--z-up] [--turns <n>]] [--simple-model]
                  [--data-dir <dir>] [--screenshot <file.bmp> [--screenshot-after <s>]] [--seconds <n>]
    bbr_simulator --headless [--seconds <n>] [...]     no window: prints the state once a second (tests)

  Transport options as for the Monaco host tools (Transport.h): UDP on the LAN by default, --sat <device>
  [--sat-bridge <radio>], --ble. Keys: W/S drive, A/D turn, Q/E neck lean (while no remote sends), Space pause,
  R reset; drag to turn the camera, scroll to zoom.
*/
#include "SimLink.h"
#include "DroidView.h"
#include "SimParams.h"
#include "SimTelemetry.h"
#include "ModelAnimator.h"
#include "ModelFiles.h"

#include <SDL3/SDL.h>
#include "imgui.h"
#include "imgui_impl_sdl3.h"
#include "imgui_impl_sdlrenderer3.h"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <functional>
#include <string>
#include <unistd.h>

using bb::rmt::ParameterRegistry;
using bb::rmt::ParameterGroup;
using bb::rmt::Parameter;
using bb::rmt::TelemetryRegistry;
using bb::rmt::TelemetryGroup;

namespace ui {
    const ImU32 BG       = IM_COL32(14, 18, 24, 255);
    const ImU32 PANEL    = IM_COL32(20, 26, 34, 255);
    const ImU32 PANEL2   = IM_COL32(15, 20, 27, 255);
    const ImU32 BORDER   = IM_COL32(29, 36, 48, 255);
    const ImU32 TEXT     = IM_COL32(233, 237, 243, 255);
    const ImU32 MUTED    = IM_COL32(147, 160, 180, 255);
    const ImU32 ACCENT   = IM_COL32(255, 138, 61, 255);
    const ImU32 BLUE     = IM_COL32(111, 182, 255, 255);
    const ImU32 OK       = IM_COL32(79, 209, 161, 255);
    const ImU32 WARN     = IM_COL32(226, 104, 90, 255);
}

struct AppOptions {
    SimOptions sim;
    std::string dataDir, model, screenshot, tab, urdf;
    bool zUp = false, simpleModel = false, headless = false;
    int turns = 0;
    double seconds = 0, screenshotAfter = 3;
    float camOffset = 30;      // degrees from straight behind (follow camera)
    bool course = false;
};

static void usage() {
    ::printf("bbr_simulator -- a simulated D-O for remotes and the Transmitter app\n\n"
           "Usage: bbr_simulator [options]\n\n"
           "  --name <name>         what remotes see when they search (default: DOSim)\n"
           "  --model <file>        an OBJ or STL model instead of the built-in one (unarticulated)\n"
           "    --z-up, --turns <n> its up axis is z / turn it by n quarter turns\n"
           "  --urdf <file>         this URDF model (default: the model \"DO\" from the model folders, see apps/models)\n"
           "  --simple-model        the simple built-in D-O instead of the URDF model\n"
           "  --tab <tab>           open the panel on this tab: drive, droid (parameters) or physics\n"
           "  --cam-offset <deg>    camera angle from straight behind at the start (default 30; 90 = from the right)\n"
           "  --course              start with the obstacle course\n"
           "  --data-dir <dir>      where pairing and mixes are kept (default: the app's settings folder)\n"
           "  --headless            no window: print the state once a second\n"
           "  --seconds <n>         stop after n seconds\n"
           "  --screenshot <f.bmp>  save the window after --screenshot-after seconds (default 3)\n\n"
           "%s\n"
           "Keys: W/S drive, A/D turn, Q/E neck lean (while no remote sends), Space pause, R reset.\n", transportHelp());
}

static bool parseArgs(int argc, char** argv, AppOptions& o) {
    std::vector<std::string> rest;
    if(!parseTransportOptions(argc, argv, o.sim.transport, rest)) return false;
    for(size_t i = 0; i < rest.size(); i++) {
        const std::string& a = rest[i];
        auto next = [&](std::string& v) { if(i + 1 >= rest.size()) { fprintf(stderr, "%s needs a value\n", a.c_str()); return false; } v = rest[++i]; return true; };
        std::string v;
        if(a == "--name") { if(!next(o.sim.name)) return false; }
        else if(a == "--model") { if(!next(o.model)) return false; }
        else if(a == "--z-up") o.zUp = true;
        else if(a == "--turns") { if(!next(v)) return false; o.turns = atoi(v.c_str()); }
        else if(a == "--simple-model") o.simpleModel = true;
        else if(a == "--urdf") { if(!next(o.urdf)) return false; }
        else if(a == "--tab") { if(!next(o.tab)) return false; }
        else if(a == "--cam-offset") { if(!next(v)) return false; o.camOffset = atof(v.c_str()); }
        else if(a == "--course") o.course = true;
        else if(a == "--data-dir") { if(!next(o.dataDir)) return false; }
        else if(a == "--headless") o.headless = true;
        else if(a == "--seconds") { if(!next(v)) return false; o.seconds = atof(v.c_str()); }
        else if(a == "--screenshot") { if(!next(o.screenshot)) return false; }
        else if(a == "--screenshot-after") { if(!next(v)) return false; o.screenshotAfter = atof(v.c_str()); }
        else { fprintf(stderr, "Unknown option %s (--help lists them)\n", a.c_str()); return false; }
    }
    if(!bb::rmt::isValidPackedName(o.sim.name, 17)) { fprintf(stderr, "Names: up to 17 characters from A-Z, a-z, 0-9 and _\n"); return false; }
    return true;
}

// Pairing, mixes and the BLE node ID are kept in the data directory: the app works there.
static void enterDataDir(AppOptions& o) {
    if(!o.model.empty()) o.model = std::filesystem::absolute(o.model).string();
    if(!o.screenshot.empty()) o.screenshot = std::filesystem::absolute(o.screenshot).string();
    std::string dir = o.dataDir;
    if(dir.empty()) if(char* pp = SDL_GetPrefPath("Bavarian Builders", "BBRSimulator")) { dir = pp; SDL_free(pp); }
    if(!dir.empty()) {
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        if(chdir(dir.c_str()) != 0) fprintf(stderr, "Can't work in %s; pairing goes to the current directory\n", dir.c_str());
    }
    o.sim.stateFile = "pairing_" + o.sim.name + "_" + transportKey(o.sim.transport) + ".bin";
}

static int runHeadless(AppOptions& o) {
    SimLink link;
    simparams::registerDroidParameters(link);
    simtelemetry::registerChannels(link);
    simparams::loadPhysics(link, "physics.txt");
    link.start(o.sim);
    double travelled = 0, lastX = 0;
    bool wasLive = false;
    unsigned long start = millis(), lastPrint = 0;
    while(o.seconds <= 0 || millis() - start < o.seconds * 1000) {
        SimSnapshot s = link.snapshot();
        if(!s.error.empty()) { printf("%s\n", s.error.c_str()); return 1; }
        travelled += fabs(s.distL + s.distR) / 2 - lastX; lastX = fabs(s.distL + s.distR) / 2;
        wasLive = wasLive || s.remoteLive;
        if(millis() - lastPrint >= 1000) {
            lastPrint = millis();
            ::printf("SIM t=%.1f mode=%s x=%.2f z=%.2f v=%.0fmm/s pitch=%.1f remote=%s rate=%.0f paired=%zu\n", s.t, dosim::modeName(s.mode),
                   s.wX, s.wZ, s.xd * 1000, s.pitch, s.remoteLive ? "live" : "-", s.packetRate, s.paired.size());
        }
        delay(10);
    }
    SimSnapshot s = link.snapshot();
    ::printf("SIM done: remote %s, %.2f m from the start\n", wasLive ? "drove" : "never sent", hypot(s.wX, s.wZ));
    link.stop();
    return 0;
}

static ImFont* loadFont(ImGuiIO& io) {
    static const char* candidates[] = {
        "/System/Library/Fonts/Supplemental/Arial.ttf", "/System/Library/Fonts/Helvetica.ttc",
        "/usr/share/fonts/google-noto/NotoSans-Regular.ttf", "/usr/share/fonts/google-noto-vf/NotoSans[wght].ttf",
        "/usr/share/fonts/noto/NotoSans-Regular.ttf", "/usr/share/fonts/truetype/noto/NotoSans-Regular.ttf",
        "/usr/share/fonts/dejavu-sans-fonts/DejaVuSans.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    };
    for(const char* path: candidates) {
        if(FILE* f = fopen(path, "rb")) {
            fclose(f);
            if(ImFont* font = io.Fonts->AddFontFromFileTTF(path, 16.0f)) return font;
        }
    }
    return io.Fonts->AddFontDefault();
}

static void setupStyle() {
    ImGui::StyleColorsDark();
    ImGuiStyle& style = ImGui::GetStyle();
    style.WindowRounding = 14; style.FrameRounding = 8; style.GrabRounding = 8;
    style.WindowPadding = ImVec2(18, 16); style.FramePadding = ImVec2(10, 6); style.ItemSpacing = ImVec2(10, 8);
    style.FrameBorderSize = 1;
    const ImU32 raised = IM_COL32(34, 42, 54, 255), raisedHi = IM_COL32(48, 58, 74, 255), well = IM_COL32(11, 15, 20, 255);
    style.Colors[ImGuiCol_WindowBg] = ImColor(ui::PANEL);
    style.Colors[ImGuiCol_Border] = style.Colors[ImGuiCol_Separator] = ImColor(ui::BORDER);
    style.Colors[ImGuiCol_Button] = ImColor(raised);
    style.Colors[ImGuiCol_ButtonHovered] = ImColor(IM_COL32(60, 46, 34, 255));
    style.Colors[ImGuiCol_ButtonActive] = ImColor(ui::ACCENT);
    for(ImGuiCol c: {ImGuiCol_TitleBg, ImGuiCol_TitleBgActive, ImGuiCol_TitleBgCollapsed}) style.Colors[c] = ImColor(ui::PANEL2);
    for(ImGuiCol c: {ImGuiCol_Header, ImGuiCol_FrameBgActive}) style.Colors[c] = ImColor(raised);
    for(ImGuiCol c: {ImGuiCol_HeaderHovered, ImGuiCol_FrameBgHovered}) style.Colors[c] = ImColor(raisedHi);
    style.Colors[ImGuiCol_HeaderActive] = ImColor(IM_COL32(74, 50, 32, 255));
    for(ImGuiCol c: {ImGuiCol_CheckMark, ImGuiCol_SliderGrab, ImGuiCol_SliderGrabActive, ImGuiCol_PlotLines}) style.Colors[c] = ImColor(ui::ACCENT);
    for(ImGuiCol c: {ImGuiCol_Tab, ImGuiCol_TabDimmed}) style.Colors[c] = ImColor(raised);
    style.Colors[ImGuiCol_TabHovered] = ImColor(raisedHi);
    for(ImGuiCol c: {ImGuiCol_TabSelected, ImGuiCol_TabDimmedSelected}) style.Colors[c] = ImColor(IM_COL32(74, 50, 32, 255));
    for(ImGuiCol c: {ImGuiCol_TabSelectedOverline, ImGuiCol_TabDimmedSelectedOverline}) style.Colors[c] = ImColor(ui::ACCENT);
    style.TabRounding = 8;
    style.Colors[ImGuiCol_FrameBg] = ImColor(well);
    style.Colors[ImGuiCol_PopupBg] = ImColor(ui::PANEL);
}

// Speed over the last 10 s: setpoint (stick or position controller), ramped setpoint, actual over ground
static void speedPlot(const SimSnapshot& s, float height) {
    ImVec2 p0 = ImGui::GetCursorScreenPos(), size(ImGui::GetContentRegionAvail().x, height);
    ImGui::Dummy(size);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p0, ImVec2(p0.x + size.x, p0.y + size.y), IM_COL32(11, 15, 20, 255), 8);
    if(s.log.size() < 2) return;
    double tEnd = s.log.back().t, m = 1000;
    for(const auto& x: s.log) m = std::max({m, fabs(x.vSP), fabs(x.vCmd), fabs(x.vGround)});
    auto X = [&](double t) { return p0.x + 6 + (float)((t - (tEnd - 10)) / 10) * (size.x - 12); };
    auto Y = [&](double v) { return p0.y + size.y / 2 - (float)(v / m) * (size.y / 2 - 8); };
    dl->AddLine(ImVec2(p0.x + 6, Y(0)), ImVec2(p0.x + size.x - 6, Y(0)), ui::BORDER, 1);
    struct Series { double dosim::Sample::*f; ImU32 col; float w; };
    for(Series ser: {Series{&dosim::Sample::vSP, ui::MUTED, 1.2f}, Series{&dosim::Sample::vCmd, ui::ACCENT, 2}, Series{&dosim::Sample::vGround, ui::OK, 2}}) {
        for(size_t i = 1; i < s.log.size(); i++)
            dl->AddLine(ImVec2(X(s.log[i - 1].t), Y(s.log[i - 1].*ser.f)), ImVec2(X(s.log[i].t), Y(s.log[i].*ser.f)), ser.col, ser.w);
    }
    char lab[32];
    snprintf(lab, sizeof lab, "%.0f mm/s", m);
    dl->AddText(ImVec2(p0.x + 8, p0.y + 4), ui::MUTED, lab);
}

static void row(const char* label, const char* fmt, ...) {
    ImGui::TableNextRow();
    ImGui::TableNextColumn(); ImGui::TextColored(ImColor(ui::MUTED), "%s", label);
    ImGui::TableNextColumn();
    va_list ap; va_start(ap, fmt);
    char buf[128]; vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    ImGui::TextUnformatted(buf);
}

// One line per parameter: label, slider (ctrl-click to type a value), help as tooltip
static void parameterSlider(const char* id, const char* label, float v, float lo, float hi, const char* unit, const std::string& help,
                            const std::function<void(float)>& set) {
    ImGui::PushID(id);
    ImGui::TextColored(ImColor(ui::MUTED), "%s%s%s%s", label, *unit ? " (" : "", unit, *unit ? ")" : "");
    if(!help.empty() && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", help.c_str());
    ImGui::SetNextItemWidth(-1);
    int dec = hi - lo >= 100 ? 0 : hi - lo >= 10 ? 1 : hi - lo >= 1 ? 2 : 3;
    char fmt[16]; snprintf(fmt, sizeof fmt, "%%.%df", dec);
    if(ImGui::SliderFloat("##v", &v, lo, hi, fmt)) set(v);
    ImGui::PopID();
}

// The droid's firmware parameters (registry): the same values a configurator sees and changes over Monaco
static void droidParametersPanel() {
    ImGui::TextColored(ImColor(ui::MUTED), "As on the droid: the Transmitter's Parameters tab\nshows and changes these too.");
    if(ImGui::Button("Save")) simparams::saveDroidParameters();
    if(ImGui::IsItemHovered()) ImGui::SetTooltip("Keep these values for the next start (as \"Save on droid\")");
    ImGui::SameLine();
    if(ImGui::Button("Firmware defaults")) simparams::resetDroidParameters();
    ImGui::BeginChild("droidparams");
    ParameterRegistry& reg = ParameterRegistry::global();
    for(uint8_t gi = 0; gi < reg.numGroups(); gi++) {
        ParameterGroup* g = reg.groupAt(gi);
        if(!ImGui::CollapsingHeader(g->name().c_str(), gi < 2 ? ImGuiTreeNodeFlags_DefaultOpen : 0)) continue;
        for(uint8_t pi = 0; pi < g->numParameters(); pi++) {
            Parameter* p = g->parameterAt(pi);
            std::string id = g->name() + "." + p->name();
            bool notSim = p->helpText().find("(not simulated") != std::string::npos;
            if(notSim) ImGui::PushStyleVar(ImGuiStyleVar_Alpha, 0.55f);
            if(p->type() == Parameter::TYPE_BOOL) {
                bool b = p->asBool();
                ImGui::PushID(id.c_str());
                if(ImGui::Checkbox(p->name().c_str(), &b)) p->set(b ? 1 : 0);
                if(ImGui::IsItemHovered()) ImGui::SetTooltip("%s", p->helpText().c_str());
                ImGui::PopID();
            } else {
                float lo = (float)Parameter::toDouble(p->type(), p->minValue()), hi = (float)Parameter::toDouble(p->type(), p->maxValue());
                parameterSlider(id.c_str(), p->name().c_str(), p->asFloat(), lo, hi, "", p->helpText(), [p](float v) { p->set(v); });
            }
            if(notSim) ImGui::PopStyleVar();
        }
    }
    ImGui::EndChild();
}

// The model's physics: private to the simulator
static void physicsPanel(SimLink& link) {
    ImGui::TextColored(ImColor(ui::MUTED), "The simulated droid's build. Only here, not\nvisible to remotes.");
    if(ImGui::Button("Save")) simparams::savePhysics(link, "physics.txt");
    ImGui::SameLine();
    if(ImGui::Button("Defaults")) simparams::resetPhysics(link);
    // floor presets (constant and viscous rolling resistance), as in the BB-8 simulation
    int ground = -1;
    double crr = link.param(&dosim::Params::crr), cr = link.param(&dosim::Params::cRoll);
    for(int i = 0; i < dosim::NUM_GROUNDS; i++) if(fabs(crr - dosim::GROUNDS[i].crr) < 1e-9 && fabs(cr - dosim::GROUNDS[i].cRoll) < 1e-9) ground = i;
    ImGui::SetNextItemWidth(-60);
    if(ImGui::BeginCombo("Ground", ground >= 0 ? dosim::GROUNDS[ground].label : "Custom")) {
        for(int i = 0; i < dosim::NUM_GROUNDS; i++)
            if(ImGui::Selectable(dosim::GROUNDS[i].label, i == ground)) {
                link.setParam(&dosim::Params::crr, dosim::GROUNDS[i].crr);
                link.setParam(&dosim::Params::cRoll, dosim::GROUNDS[i].cRoll);
            }
        ImGui::EndCombo();
    }
    ImGui::BeginChild("physics");
    const char* section = "";
    bool open = false;
    for(int i = 0; i < simparams::NUM_PHYSICS; i++) {
        const simparams::PhysicsDef& d = simparams::PHYSICS[i];
        if(strcmp(section, d.section) != 0) { section = d.section; open = ImGui::CollapsingHeader(section, i == 0 ? ImGuiTreeNodeFlags_DefaultOpen : 0); }
        if(!open) continue;
        if(d.boolField) {
            bool b = link.boolParam(d.boolField);
            ImGui::PushID(d.key);
            if(ImGui::Checkbox(d.label, &b)) link.setBoolParam(d.boolField, b);
            ImGui::PopID();
        } else if(d.step >= 2) {   // a sign: -1 or +1
            int v = link.param(d.field) < 0 ? 0 : 1;
            ImGui::PushID(d.key);
            ImGui::TextColored(ImColor(ui::MUTED), "%s", d.label);
            if(ImGui::RadioButton("-1", v == 0)) link.setParam(d.field, -1);
            ImGui::SameLine();
            if(ImGui::RadioButton("+1", v == 1)) link.setParam(d.field, 1);
            ImGui::PopID();
        } else {
            double dosim::Params::* f = d.field;
            parameterSlider(d.key, d.label, (float)link.param(f), (float)d.min, (float)d.max, d.unit, "", [&link, f](float v) { link.setParam(f, v); });
        }
    }
    ImGui::EndChild();
}

static void drivePanel(SimLink& link, const SimSnapshot& s, const AppOptions& o, bool& camFollow);

// ---- the obstacle course as scene triangles (world frame: x forward, y up, z right)
static void addTri(std::vector<DroidView::SceneTri>& out, const double* a, const double* b, const double* c, float r, float g, float bl) {
    DroidView::SceneTri t;
    for(int k = 0; k < 3; k++) { t.v[k] = (float)a[k]; t.v[3 + k] = (float)b[k]; t.v[6 + k] = (float)c[k]; }
    t.r = r; t.g = g; t.b = bl;
    out.push_back(t);
}
// a box from its eight corners (corner i: bit 0 = +x, bit 1 = +y, bit 2 = +z)
static void addBox(std::vector<DroidView::SceneTri>& out, const double c[8][3], float r, float g, float b) {
    static const int f[6][4] = {{0, 2, 3, 1}, {4, 5, 7, 6}, {0, 1, 5, 4}, {2, 6, 7, 3}, {0, 4, 6, 2}, {1, 3, 7, 5}};
    for(auto& q: f) { addTri(out, c[q[0]], c[q[1]], c[q[2]], r, g, b); addTri(out, c[q[0]], c[q[2]], c[q[3]], r, g, b); }
}
static void courseScene(const dosim::Course& course, double seesawAngle, const std::vector<bool>& hit, std::vector<DroidView::SceneTri>& out) {
    static std::vector<DroidView::SceneTri> ramps;   // static: the surface profile doesn't change
    if(ramps.empty()) {
        for(const auto& r: course.ramps) {
            double x0 = r.x0 - 0.3, len = 2 * r.L + r.P + 0.6, w = course.W / 2 + course.bevel;
            int nx = (int)ceil(len / 0.05), nz = 8;
            auto P = [&](int i, int k, double* p) { p[0] = x0 + len * i / nx; p[2] = -w + 2 * w * k / nz; p[1] = course.heightAt(p[0], p[2]) + 0.003; };
            for(int i = 0; i < nx; i++)
                for(int k = 0; k < nz; k++) {
                    double a[3], b[3], c[3], d[3];
                    P(i, k, a); P(i + 1, k, b); P(i + 1, k + 1, c); P(i, k + 1, d);
                    if(a[1] + b[1] + c[1] + d[1] < 0.02) continue;   // flat ground: the grey plane shows
                    addTri(ramps, a, b, c, 0.60f, 0.64f, 0.68f); addTri(ramps, a, c, d, 0.60f, 0.64f, 0.68f);
                }
        }
    }
    out = ramps;
    // seesaw: plank on its pivot, base under it
    const auto& sw = course.seesaw;
    double ca = cos(seesawAngle), sa = sin(seesawAngle), plank[8][3], base[8][3];
    for(int i = 0; i < 8; i++) {
        double x = (i & 1) ? sw.L / 2 : -sw.L / 2, y = (i & 2) ? 0 : -0.04, z = (i & 4) ? course.W / 2 : -course.W / 2;
        plank[i][0] = sw.xp + x * ca - y * sa; plank[i][1] = sw.hp + x * sa + y * ca; plank[i][2] = z;
        base[i][0] = sw.xp + ((i & 1) ? 0.08 : -0.08); base[i][1] = (i & 2) ? sw.hp - 0.02 : 0; base[i][2] = z;
    }
    addBox(out, plank, 0.69f, 0.54f, 0.35f);
    addBox(out, base, 0.33f, 0.38f, 0.42f);
    // cones: orange, red and tipped over once hit
    for(size_t i = 0; i < course.cones.size(); i++) {
        const auto& c = course.cones[i];
        bool h = i < hit.size() && hit[i];
        double tilt = h ? 0.5 : 0, ct = cos(tilt), st = sin(tilt);
        auto P = [&](double x, double y, double z, double* p) { p[0] = c.x + x * ct - y * st; p[1] = x * st + y * ct; p[2] = c.z + z; };
        const int N = 16;
        double tip[3];
        P(0, c.h, 0, tip);
        for(int k = 0; k < N; k++) {
            double a0 = 2 * M_PI * k / N, a1 = 2 * M_PI * (k + 1) / N, p0[3], p1[3];
            P(c.r * cos(a0), 0, c.r * sin(a0), p0);
            P(c.r * cos(a1), 0, c.r * sin(a1), p1);
            addTri(out, p0, p1, tip, h ? 0.84f : 0.91f, h ? 0.16f : 0.45f, h ? 0.16f : 0.16f);
        }
    }
}

static void panel(SimLink& link, const SimSnapshot& s, const AppOptions& o, bool& camFollow) {
    ImGuiIO& io = ImGui::GetIO();
    float w = 380;
    ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x - w - 12, 12));
    ImGui::SetNextWindowSize(ImVec2(w, io.DisplaySize.y - 24));
    ImGui::Begin("D-O Simulator", nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);
    if(!ImGui::BeginTabBar("tabs")) { ImGui::End(); return; }
    static bool first = true;   // --tab: selected once, at the start
    auto flags = [&](const char* key) { return first && o.tab == key ? ImGuiTabItemFlags_SetSelected : 0; };
    if(ImGui::BeginTabItem("Drive", nullptr, flags("drive"))) { drivePanel(link, s, o, camFollow); ImGui::EndTabItem(); }
    if(ImGui::BeginTabItem("Droid parameters", nullptr, flags("droid"))) { droidParametersPanel(); ImGui::EndTabItem(); }
    if(ImGui::BeginTabItem("Physics", nullptr, flags("physics"))) { physicsPanel(link); ImGui::EndTabItem(); }
    first = false;
    ImGui::EndTabBar();
    ImGui::End();
}

static void drivePanel(SimLink& link, const SimSnapshot& s, const AppOptions& o, bool& camFollow) {
    ImGui::SeparatorText("Connection");
    if(!s.error.empty()) ImGui::TextColored(ImColor(ui::WARN), "%s", s.error.c_str());
    else if(!s.ready) ImGui::TextColored(ImColor(ui::MUTED), "Starting...");
    else {
        ImGui::Text("\"%s\" on %s", o.sim.name.c_str(), s.transport.c_str());
        if(s.paired.empty()) ImGui::TextColored(ImColor(ui::MUTED), "Not paired: search for \"%s\" from a remote\nor the Transmitter app, and pair.", o.sim.name.c_str());
        else {
            std::string names;
            for(auto& n: s.paired) names += (names.empty() ? "" : ", ") + n;
            ImGui::Text("Paired with %s", names.c_str());
        }
        if(s.remoteLive) ImGui::TextColored(ImColor(ui::OK), "Remote drives: %.0f packets/s", s.packetRate);
        else ImGui::TextColored(ImColor(ui::MUTED), "No remote sending: the keyboard drives");
    }

    ImGui::SeparatorText("Drive");
    bool on = s.input.driveOn;
    if(ImGui::Checkbox("Drive on", &on)) link.setDriveOn(on);
    ImGui::SameLine();
    if(ImGui::Button(s.paused ? "Resume" : "Pause")) link.setPaused(!s.paused);
    ImGui::SameLine();
    if(ImGui::Button("Reset")) link.reset();
    static const char* modes[] = {"Velocity", "Position", "Auto position"};
    int mode = s.driveMode;
    ImGui::SetNextItemWidth(170);
    if(ImGui::Combo("Mode", &mode, modes, 3)) link.setDriveMode(mode);
    static const double scales[] = {1, 0.5, 0.25, 0.1};
    static const char* scaleNames[] = {"Real time", "0.5x", "0.25x", "0.1x"};
    int sc = 0;
    for(int i = 0; i < 4; i++) if(fabs(s.timeScale - scales[i]) < 1e-6) sc = i;
    ImGui::SetNextItemWidth(170);
    if(ImGui::Combo("Speed", &sc, scaleNames, 4)) link.setTimeScale(scales[sc]);
    ImGui::Checkbox("Camera follows", &camFollow);
    bool course = s.course;
    if(ImGui::Checkbox("Obstacle course", &course)) link.setCourse(course);
    if(ImGui::IsItemHovered()) ImGui::SetTooltip("Slalom, ramps at 5 / 10 / 12.5 / 15 %%, a seesaw -- straight ahead (resets the droid)");

    ImGui::SeparatorText("Droid");
    if(ImGui::BeginTable("readout", 2, ImGuiTableFlags_SizingStretchProp)) {
        row("Mode", "%s", dosim::modeName(s.mode));
        row("Speed over ground", "%.0f mm/s", s.xd * 1000);
        row("Setpoint / ramped", "%.0f / %.0f mm/s", s.goalVel, s.curVel);
        row("Pitch (IMU)", "%.1f deg", s.pitch);
        row("Neck servo", "%.1f deg", s.neckGoal);
        row("PWM left / right", "%.0f / %.0f", s.pwmL, s.pwmR);
        row("Yaw rate", "%.0f deg/s", s.psiDot * dosim::R2D);
        row("Lateral accel.", "%.2f of %.1f m/s2", s.lateralAccel, s.lateralLimit);
        row("Inputs vel / turn", "%.2f / %.2f", s.input.vel, s.input.rot);
        if(s.course) row("Cones hit", "%d of %zu", s.conesHit, s.coneHit.size());
        row("Time", "%.1f s", s.t);
        ImGui::EndTable();
    }
    ImGui::SeparatorText("Speed, last 10 s");
    speedPlot(s, 120);
    ImGui::TextColored(ImColor(ui::MUTED), "setpoint");  ImGui::SameLine();
    ImGui::TextColored(ImColor(ui::ACCENT), "ramped");   ImGui::SameLine();
    ImGui::TextColored(ImColor(ui::OK), "over ground");
    ImGui::Spacing();
    ImGui::TextColored(ImColor(ui::MUTED), "W/S drive, A/D turn, Q/E neck lean, Space pause,\nR reset. Drag to turn the camera, scroll to zoom.");
}

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    if(wantsHelp(argc, argv)) { usage(); return 0; }
    AppOptions opt;
    if(!parseArgs(argc, argv, opt)) return 1;
    enterDataDir(opt);
    if(opt.headless) return runHeadless(opt);

    if(!SDL_Init(SDL_INIT_VIDEO)) { fprintf(stderr, "SDL_Init: %s\n", SDL_GetError()); return 1; }
    SDL_Window* window = SDL_CreateWindow("BBRemotes Simulator -- D-O", 1400, 860, SDL_WINDOW_RESIZABLE | SDL_WINDOW_HIGH_PIXEL_DENSITY);
    if(window == nullptr) { fprintf(stderr, "SDL_CreateWindow: %s\n", SDL_GetError()); return 1; }
    SDL_Renderer* renderer = SDL_CreateRenderer(window, nullptr);
    if(renderer == nullptr) { fprintf(stderr, "SDL_CreateRenderer: %s\n", SDL_GetError()); return 1; }
    SDL_SetRenderVSync(renderer, 1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    setupStyle();
    loadFont(io);
    ImGui_ImplSDL3_InitForSDLRenderer(window, renderer);
    ImGui_ImplSDLRenderer3_Init(renderer);

    DroidView droid;
    std::string modelStatus;
    if(!opt.model.empty()) {
        std::string err;
        if(!droid.loadFile(opt.model, opt.zUp, opt.turns, err)) modelStatus = err;
    }
    // the URDF model (also what remotes are told to show), unless an OBJ/STL or the simple model was asked for
    if(!droid.loaded() && !opt.simpleModel) {
        std::string path = !opt.urdf.empty() ? opt.urdf : findDroidModel(opt.sim.modelName, "models");
        std::string err;
        if(!path.empty() && !droid.loadURDF(path, err)) modelStatus = err;
        if(droid.isURDF()) printf("Model: %s\n", path.c_str());
    }
    if(!droid.loaded() && (opt.simpleModel || !DroidView::haveBuiltinDO() || !droid.loadDO())) droid.loadSimpleDO();
    if(!modelStatus.empty()) fprintf(stderr, "%s -- showing the built-in model\n", modelStatus.c_str());

    SimLink link;
    simparams::registerDroidParameters(link);
    simtelemetry::registerChannels(link);
    simparams::loadPhysics(link, "physics.txt");
    link.start(opt.sim);
    if(opt.course) link.setCourse(true);
    ModelAnimator animator;
    if(droid.isURDF()) animator.setModel(&droid.urdf());
    dosim::Course courseGeometry;                    // for drawing (the simulation thread has its own)
    std::vector<DroidView::SceneTri> scene;

    DroidView::Camera cam;
    cam.elevation = 16; cam.distance = 1.3f;
    float camOffset = opt.camOffset;   // degrees from straight behind (follow mode)
    bool camFollow = true;
    dosim::Input local;
    unsigned long appStart = millis(), lastFrame = millis();
    bool done = false, screenshotDone = opt.screenshot.empty();
    while(!done) {
        if(opt.seconds > 0 && millis() - appStart > opt.seconds * 1000) done = true;
        SDL_Event e;
        while(SDL_PollEvent(&e)) {
            ImGui_ImplSDL3_ProcessEvent(&e);
            if(e.type == SDL_EVENT_QUIT) done = true;
            if(e.type == SDL_EVENT_KEY_DOWN && !e.key.repeat && !io.WantTextInput) {   // (not while typing a value)
                SimSnapshot s = link.snapshot();
                if(e.key.scancode == SDL_SCANCODE_SPACE) link.setPaused(!s.paused);
                if(e.key.scancode == SDL_SCANCODE_R) link.reset();
            }
        }
        float dt = (millis() - lastFrame) / 1000.0f;
        lastFrame = millis();

        // Keyboard: ramps towards the keys' value (3/s), back to 0 when released -- as in the browser simulation
        const bool* keys = SDL_GetKeyboardState(nullptr);
        auto keyAxis = [&](double& v, SDL_Scancode pos, SDL_Scancode neg, double rate) {
            // keeps driving while sliders are used -- only typing into a field takes the keys
            double goal = io.WantTextInput ? 0 : (keys[pos] ? 1 : 0) - (keys[neg] ? 1 : 0);
            double d = goal - v, mx = rate * dt;
            v += std::max(-mx, std::min(mx, d));
        };
        keyAxis(local.vel, SDL_SCANCODE_W, SDL_SCANCODE_S, 3);
        keyAxis(local.rot, SDL_SCANCODE_D, SDL_SCANCODE_A, 3);
        keyAxis(local.lean, SDL_SCANCODE_E, SDL_SCANCODE_Q, 2);
        link.setLocalInput(local);

        SimSnapshot s = link.snapshot();

        ImGui_ImplSDLRenderer3_NewFrame();
        ImGui_ImplSDL3_NewFrame();
        ImGui::NewFrame();

        // camera: drag on the 3D view turns it, the wheel zooms
        if(!io.WantCaptureMouse) {
            if(ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
                camOffset -= io.MouseDelta.x * 0.35f;
                cam.elevation = std::max(2.0f, std::min(80.0f, cam.elevation + io.MouseDelta.y * 0.25f));
            }
            if(io.MouseWheel != 0) cam.distance = std::max(0.4f, std::min(6.0f, cam.distance * powf(0.9f, io.MouseWheel)));
        }
        if(camFollow) cam.azimuth = (float)(atan2(-cos(s.psi), -sin(s.psi)) * dosim::R2D) + camOffset;
        else cam.azimuth = 40 + camOffset;

        ImDrawList* bg = ImGui::GetBackgroundDrawList();
        ImVec2 ds = io.DisplaySize;
        bg->AddRectFilled(ImVec2(0, 0), ds, ui::BG);
        float viewW = ds.x - 380 - 24;
        ImVec2 center(viewW / 2, ds.y * 0.55f);
        float focal = std::min(viewW, ds.y) * 1.1f;
        if(droid.isURDF()) {
            // the model's joints from the simulation's own telemetry channels, through the model's bindings --
            // exactly what a transmitter does with the stream
            std::map<std::string, float> channels;
            TelemetryRegistry& treg = TelemetryRegistry::global();
            for(uint8_t gi = 0; gi < treg.numGroups(); gi++) {
                TelemetryGroup* g = treg.groupAt(gi);
                for(uint8_t ci = 0; ci < g->numChannels(); ci++) channels[g->name() + "." + g->channelAt(ci)->name()] = g->channelAt(ci)->value();
            }
            ModelAnimator::Base base;
            base.valid = true; base.speed = (float)s.xd; base.pitch = (float)s.pitch;
            base.heading = (float)fmod(fmod(s.psi * dosim::R2D, 360) + 360, 360);
            animator.update(dt, channels, base);
            std::map<std::string, float> joints = animator.joints();
            joints["base_x"] = joints["base_y"] = 0;   // the camera follows: the ground moves under the droid
            // on the course, the world moves down under the droid as it climbs (the camera stays with the droid)
            float lift = (float)s.groundHeight;
            if(s.course) { courseScene(courseGeometry, s.seesawAngle, s.coneHit, scene); droid.setScene(&scene, (float)s.wX, lift + (float)s.wheelRadius, (float)s.wZ); }
            else droid.setScene(nullptr, 0, 0, 0);
            DroidView::drawGround(bg, center, focal, cam, (float)-s.wheelRadius - lift, animator.positionX(), -animator.positionY(), &s.trail);
            droid.drawURDF(bg, center, focal, cam, joints, (float)-s.wheelRadius);
        } else {
        DroidView::Pose pose;
        pose.yaw = (float)(s.psi * dosim::R2D);
        pose.bodyTilt = (float)(s.th * dosim::R2D);
        pose.neckTilt = (float)(s.phi * dosim::R2D);
        pose.wheelAngle = (float)(s.distL / s.wheelRadius);
        pose.wheelAngleR = (float)(s.distR / s.wheelRadius);
        pose.headPitch = (float)s.headPitch; pose.headHeading = (float)s.headHeading; pose.headRoll = (float)s.headRoll;
        float lift = (float)s.groundHeight;
        if(s.course) { courseScene(courseGeometry, s.seesawAngle, s.coneHit, scene); droid.setScene(&scene, (float)s.wX, lift + (float)s.wheelRadius, (float)s.wZ); }
        else droid.setScene(nullptr, 0, 0, 0);
        DroidView::drawGround(bg, center, focal, cam, (float)-s.wheelRadius - lift, (float)s.wX, (float)s.wZ, &s.trail);
        droid.draw(bg, center, focal, cam, pose);
        }
        if(s.paused) bg->AddText(ImVec2(24, 20), ui::ACCENT, "Paused (Space)");
        else if(s.timeScale != 1) { char b[40]; snprintf(b, sizeof b, "Slow motion: %.2gx", s.timeScale); bg->AddText(ImVec2(24, 20), ui::ACCENT, b); }

        panel(link, s, opt, camFollow);

        ImGui::Render();
        SDL_SetRenderScale(renderer, io.DisplayFramebufferScale.x, io.DisplayFramebufferScale.y);
        SDL_SetRenderDrawColor(renderer, 14, 18, 24, 255);
        SDL_RenderClear(renderer);
        ImGui_ImplSDLRenderer3_RenderDrawData(ImGui::GetDrawData(), renderer);
        if(!screenshotDone && millis() - appStart > opt.screenshotAfter * 1000) {
            if(SDL_Surface* shot = SDL_RenderReadPixels(renderer, nullptr)) {
                if(SDL_SaveBMP(shot, opt.screenshot.c_str())) printf("Screenshot saved to %s\n", opt.screenshot.c_str());
                SDL_DestroySurface(shot);
            }
            screenshotDone = true;
        }
        SDL_RenderPresent(renderer);
    }
    link.stop();
    ImGui_ImplSDLRenderer3_Shutdown();
    ImGui_ImplSDL3_Shutdown();
    ImGui::DestroyContext();
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}
