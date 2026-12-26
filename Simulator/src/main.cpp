/*
  Monaco Simulator -- a simulated droid that remotes pair with like with the real droid: a Monaco receiver with
  the droid's inputs and default mixes, driving the droid's simulation (a plugin, see include/BBSimPlugin.h: D-O,
  BB-8), drawn with Monaco Deck's 3D view. No SimBridge and no browser in between; the simulation runs on its
  own thread in real time, independent of the drawing.

    MonacoSimulator [--droid do|bb8|<plugin file>] [transport options] [--name <name>] [--model <file> [--z-up]
                  [--turns <n>]] [--simple-model] [--data-dir <dir>] [--screenshot <file.bmp> [--screenshot-after <s>]]
                  [--seconds <n>]
    MonacoSimulator --headless [--seconds <n>] [...]     no window: prints the state once a second (tests)

  Transport options as for the Monaco host tools (Transport.h): UDP on the LAN by default, --sat <device>
  [--sat-bridge <radio>], --ble. Keys (while no remote sends) as the plugin says, e.g. W/S A/D drive, arrows head pitch / roll, Q/E head yaw;
  Space pause, R reset; drag to turn the camera, scroll to zoom; Ctrl + / Ctrl - / Ctrl 0 the size of the panel.
*/
#include "SimLink.h"
#include "DroidView.h"
#include "SimPlugin.h"
#include "SimParams.h"
#include "SimTelemetry.h"
#include "ModelAnimator.h"
#include "AppIcon.h"
#include "ModelFiles.h"

#include <SDL3/SDL.h>
#include "imgui.h"
#include "SystemFont.h"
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
    std::string droid = "do", program;
    std::string dataDir, model, screenshot, tab, urdf;
    std::string keyFile;                // the password's key (never the password) is kept here
    bool zUp = false, simpleModel = false, headless = false;
    int turns = 0;
    double seconds = 0, screenshotAfter = 3;
    float camOffset = 30;      // degrees from straight behind (follow camera)
    bool course = false;
};

static void usage() {
    ::printf("MonacoSimulator -- a simulated droid for remotes and Monaco Deck\n\n"
           "Usage: MonacoSimulator [options]\n\n"
           "  --droid <id|file>     the droid: a plugin from the droids folder (do, bb8) or a plugin file (default: do)\n"
           "  --name <name>         what remotes see when they search (default: the droid's, e.g. DOSim)\n"
           "  --model <file>        an OBJ or STL model instead of the URDF model (unarticulated)\n"
           "    --z-up, --turns <n> its up axis is z / turn it by n quarter turns\n"
           "  --urdf <file>         this URDF model. Default: the droid's model (e.g. DO/model.urdf), first from models/ in\n"
           "                        the data folder (see --data-dir; a builder's own models), then from the ones that come\n"
           "                        with the app (models/ next to the program, or ../models/). Printed as Model: at startup\n"
           "  --simple-model        D-O only: the simple D-O of primitives instead of the URDF model\n"
           "  --tab <tab>           open the panel on this tab: drive, droid (parameters) or physics\n"
           "  --cam-offset <deg>    camera angle from straight behind at the start (default 30; 90 = from the right)\n"
           "  --course              start with the obstacle course\n"
           "  --password <pw>       (see below) the droid's password, as a builder compiles it into a droid. Only its key\n"
           "                        is kept (in the data folder); without --password, the kept key is used\n"
           "  --data-dir <dir>      where pairing, mixes and your own models are kept (default: the app's settings folder,\n"
           "                        e.g. ~/Library/Application Support/Bavarian Builders/BBRSimulator on macOS)\n"
           "  --headless            no window: print the state once a second\n"
           "  --seconds <n>         stop after n seconds\n"
           "  --screenshot <f.bmp>  save the window after --screenshot-after seconds (default 3)\n\n"
           "%s\n"
           "Keys: as the droid's panel says (e.g. W/S A/D drive, arrows and Q/E head) while no remote sends; Space pause, R reset.\n", transportHelp());
}

static bool parseArgs(int argc, char** argv, AppOptions& o) {
    std::vector<std::string> rest;
    if(!parseTransportOptions(argc, argv, o.sim.transport, rest)) return false;
    for(size_t i = 0; i < rest.size(); i++) {
        const std::string& a = rest[i];
        auto next = [&](std::string& v) { if(i + 1 >= rest.size()) { fprintf(stderr, "%s needs a value\n", a.c_str()); return false; } v = rest[++i]; return true; };
        std::string v;
        if(a == "--name") { if(!next(o.sim.name)) return false; }
        else if(a == "--droid") { if(!next(o.droid)) return false; }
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
    if(!o.sim.name.empty() && !bb::rmt::isValidPackedName(o.sim.name, 17)) { fprintf(stderr, "Names: up to 17 characters from A-Z, a-z, 0-9 and _\n"); return false; }
    return true;
}

static bb::rmt::PairingKey loadKey(const std::string& file) {
    std::string hex;
    if(FILE* f = fopen(file.c_str(), "r")) {
        char buf[64] = {0};
        if(fgets(buf, sizeof buf, f)) hex = buf;
        fclose(f);
    }
    while(!hex.empty() && (hex.back() == '\n' || hex.back() == '\r' || hex.back() == ' ')) hex.pop_back();
    return bb::rmt::PairingKey::fromHex(hex);
}

static void saveKey(const std::string& file, const bb::rmt::PairingKey& key) {
    if(FILE* f = fopen(file.c_str(), "w")) { fprintf(f, "%s\n", key.toHex().c_str()); fclose(f); }
    else fprintf(stderr, "Can't keep the key in %s\n", file.c_str());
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
        std::filesystem::current_path(dir, ec);
        if(ec) fprintf(stderr, "Can't work in %s; pairing goes to the current directory\n", dir.c_str());
    }
    o.sim.stateFile = "pairing_" + o.sim.name + "_" + transportKey(o.sim.transport) + ".bin";
    o.keyFile = "key_" + o.sim.name + ".txt";
    if(!o.sim.transport.password.empty()) {
        o.sim.pairingKey = bb::rmt::PairingKey::fromPassword(o.sim.transport.password);
        saveKey(o.keyFile, o.sim.pairingKey);
    } else o.sim.pairingKey = loadKey(o.keyFile);
    if(o.sim.pairingKey.valid) printf("Password set (key ID %08x)\n", (unsigned)o.sim.pairingKey.keyID());
    else printf("No password: nothing can pair until one is set (--password, or in the window)\n");
}

static int runHeadless(AppOptions& o, const simcore::SimPlugin& plugin) {
    SimLink link(plugin);
    simparams::registerDroidParameters(link);
    simtelemetry::registerChannels(link);
    simparams::loadPhysics(link, simparams::physicsFile(link));
    link.start(o.sim);
    if(o.course) link.setCourse(true);
    double travelled = 0, lastX = 0, lastZ = 0;
    bool wasLive = false;
    unsigned long start = millis(), lastPrint = 0;
    while(o.seconds <= 0 || millis() - start < o.seconds * 1000) {
        SimSnapshot s = link.snapshot();
        if(!s.error.empty()) { printf("%s\n", s.error.c_str()); return 1; }
        travelled += hypot(s.state.x - lastX, s.state.z - lastZ); lastX = s.state.x; lastZ = s.state.z;
        wasLive = wasLive || s.remoteLive;
        if(millis() - lastPrint >= 1000) {
            lastPrint = millis();
            ::printf("SIM t=%.1f mode=%d x=%.2f z=%.2f v=%.0fmm/s pitch=%.1f roll=%.1f remote=%s rate=%.0f paired=%zu\n", s.state.t, s.state.telMode,
                   s.state.x, s.state.z, s.state.speed * 1000, s.state.telPitch, s.state.telRoll, s.remoteLive ? "live" : "-", s.packetRate, s.paired.size());
        }
        delay(10);
    }
    SimSnapshot s = link.snapshot();
    ::printf("SIM done: remote %s, %.2f m from the start, %.2f m travelled\n", wasLive ? "drove" : "never sent", hypot(s.state.x, s.state.z), travelled);
    link.stop();
    return 0;
}

static ImFont* loadFont(ImGuiIO& io) { return loadSystemFont(io, 16.0f); }   // SystemFont.h

// The size of the user interface: the display's scale (Windows at 150% or 200%, where SDL's window coordinates are
// pixels; 1 on macOS and on Wayland, where they are already points), times the zoom set with Ctrl + / Ctrl - / Ctrl 0
// (kept in ui_zoom.txt). px() scales a size in points of the 100% layout.
static float g_displayScale = 1, g_zoom = 1;
static float px(float v) { return v * g_displayScale * g_zoom; }

static float displayScale(SDL_Window* window) {
    float density = SDL_GetWindowPixelDensity(window), scale = SDL_GetWindowDisplayScale(window);
    return density > 0 && scale > 0 ? std::max(0.5f, std::min(4.0f, scale / density)) : 1.0f;
}

static void setupStyle();
//! The style at the current size: rebuilt from the unscaled style, then scaled (fonts too: ImGui renders them anew)
static void applyUiScale() {
    ImGui::GetStyle() = ImGuiStyle();
    setupStyle();
    ImGui::GetStyle().ScaleAllSizes(px(1));
    ImGui::GetStyle().FontScaleDpi = px(1);
}

static void loadZoom() {
    if(FILE* f = fopen("ui_zoom.txt", "r")) {
        float z;
        if(fscanf(f, "%f", &z) == 1) g_zoom = std::max(0.5f, std::min(3.0f, z));
        fclose(f);
    }
}

static void saveZoom() {
    if(FILE* f = fopen("ui_zoom.txt", "w")) { fprintf(f, "%.2f\n", g_zoom); fclose(f); }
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

// The plugin's plot over the last 10 s
static void plotPanel(const BBSimPlugin& api, const SimSnapshot& s, float height) {
    static const ImU32 colors[] = {ui::MUTED, ui::ACCENT, ui::OK, ui::BLUE};
    ImVec2 p0 = ImGui::GetCursorScreenPos(), size(ImGui::GetContentRegionAvail().x, height);
    ImGui::Dummy(size);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddRectFilled(p0, ImVec2(p0.x + size.x, p0.y + size.y), IM_COL32(11, 15, 20, 255), 8);
    if(s.plotT.size() >= 2) {
        double tEnd = s.plotT.back(), m = api.plotRange > 0 ? api.plotRange : 1;
        for(const auto& ser: s.plot) for(double v: ser) m = std::max(m, fabs(v));
        auto X = [&](double t) { return p0.x + 6 + (float)((t - (tEnd - 10)) / 10) * (size.x - 12); };
        auto Y = [&](double v) { return p0.y + size.y / 2 - (float)(v / m) * (size.y / 2 - 8); };
        dl->AddLine(ImVec2(p0.x + 6, Y(0)), ImVec2(p0.x + size.x - 6, Y(0)), ui::BORDER, 1);
        for(size_t k = 0; k < s.plot.size(); k++)
            for(size_t i = 1; i < s.plotT.size(); i++)
                dl->AddLine(ImVec2(X(s.plotT[i - 1]), Y(s.plot[k][i - 1])), ImVec2(X(s.plotT[i]), Y(s.plot[k][i])), colors[k % 4], k == 0 ? 1.2f : 2);
        char lab[32];
        snprintf(lab, sizeof lab, "%.0f %s", m, api.plotUnit ? api.plotUnit : "");
        dl->AddText(ImVec2(p0.x + 8, p0.y + 4), ui::MUTED, lab);
    }
    for(int k = 0; k < api.numPlot; k++) {
        if(k) ImGui::SameLine();
        ImGui::TextColored(ImColor(colors[k % 4]), "%s", api.plot[k].label);
    }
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
static void droidParametersPanel(SimLink& link) {
    ImGui::TextColored(ImColor(ui::MUTED), "As on the droid: Monaco Deck's Parameters tab\nshows and changes these too.");
    if(ImGui::Button("Save")) simparams::saveDroidParameters();
    if(ImGui::IsItemHovered()) ImGui::SetTooltip("Keep these values for the next start (as \"Save on droid\")");
    ImGui::SameLine();
    if(ImGui::Button("Firmware defaults")) simparams::resetDroidParameters(link);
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

static std::vector<std::string> splitChoices(const char* c) {
    std::vector<std::string> out;
    std::string cur;
    for(const char* p = c ? c : ""; *p; p++) { if(*p == '|') { out.push_back(cur); cur.clear(); } else cur += *p; }
    out.push_back(cur);
    return out;
}

// One of the plugin's parameters (physics or control), by its type
static void pluginParam(SimLink& link, int i) {
    const BBSimParam& d = link.plugin().api().params[i];
    // The name first, so it stays readable when the panel cuts the line off; the full text in the tooltip
    std::string label = d.name;
    std::string tip;
    if(d.label && *d.label && strcmp(d.label, d.name) != 0) { label += " - "; label += d.label; tip = d.label; }
    if(d.help && *d.help && (!d.label || strcmp(d.help, d.label) != 0)) { if(!tip.empty()) tip += "\n\n"; tip += d.help; }
    if(!tip.empty()) tip = std::string(d.name) + (*d.unit ? std::string(" (") + d.unit + ")" : "") + "\n\n" + tip;
    ImGui::PushID(i);
    if(d.type == BBSIM_BOOL) {
        bool b = link.param(i) != 0;
        if(ImGui::Checkbox(label.c_str(), &b)) link.setParam(i, b ? 1 : 0);
        if(!tip.empty() && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tip.c_str());
    } else if(d.type == BBSIM_SIGN) {
        int v = link.param(i) < 0 ? 0 : 1;
        ImGui::TextColored(ImColor(ui::MUTED), "%s", label.c_str());
        if(!tip.empty() && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tip.c_str());
        if(ImGui::RadioButton("-1", v == 0)) link.setParam(i, -1);
        ImGui::SameLine();
        if(ImGui::RadioButton("+1", v == 1)) link.setParam(i, 1);
    } else if(d.type == BBSIM_CHOICE) {
        std::vector<std::string> choices = splitChoices(d.choices);
        int v = (int)link.param(i);
        ImGui::TextColored(ImColor(ui::MUTED), "%s", label.c_str());
        if(!tip.empty() && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tip.c_str());
        ImGui::SetNextItemWidth(-1);
        if(ImGui::BeginCombo("##v", v >= 0 && v < (int)choices.size() ? choices[v].c_str() : "Custom")) {
            for(int k = 0; k < (int)choices.size(); k++) if(ImGui::Selectable(choices[k].c_str(), k == v)) link.setParam(i, k);
            ImGui::EndCombo();
        }
        if(!tip.empty() && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tip.c_str());
    } else {
        parameterSlider(d.name, label.c_str(), (float)link.param(i), (float)d.min, (float)d.max, d.unit, tip, [&link, i](float v) { link.setParam(i, v); });
    }
    ImGui::PopID();
}

// The model's physics: private to the simulator
static void physicsPanel(SimLink& link) {
    const BBSimPlugin& api = link.plugin().api();
    ImGui::TextColored(ImColor(ui::MUTED), "The simulated droid's build. Only here, not\nvisible to remotes.");
    if(ImGui::Button("Save")) simparams::savePhysics(link, simparams::physicsFile(link));
    ImGui::SameLine();
    if(ImGui::Button("Defaults")) simparams::resetPhysics(link);
    // presets (choices) above the sections
    for(int i = 0; i < api.numParams; i++) if(api.params[i].kind == BBSIM_PHYSICS && api.params[i].type == BBSIM_CHOICE) pluginParam(link, i);
    ImGui::BeginChild("physics");
    std::string section;
    bool open = false, first = true;
    for(int i = 0; i < api.numParams; i++) {
        const BBSimParam& d = api.params[i];
        if(d.kind != BBSIM_PHYSICS || d.type == BBSIM_CHOICE) continue;
        if(section != d.group) { section = d.group; open = ImGui::CollapsingHeader(d.group, first ? ImGuiTreeNodeFlags_DefaultOpen : 0); first = false; }
        if(open) pluginParam(link, i);
    }
    ImGui::EndChild();
}

// The droid's password: what a builder compiles into a real droid. Changing it affects new pairings only.
static void passwordField(SimLink& link, const SimSnapshot& s, const AppOptions& o) {
    static char pw[64] = "";
    if(s.hasKey) ImGui::TextColored(ImColor(ui::MUTED), "Password set (key ID %08x)", (unsigned)s.keyID);
    else ImGui::TextColored(ImColor(ui::WARN), "No password: nothing can pair");
    ImGui::SetNextItemWidth(px(160));
    bool enter = ImGui::InputTextWithHint("##pw", s.hasKey ? "new password" : "password", pw, sizeof pw,
                                          ImGuiInputTextFlags_Password | ImGuiInputTextFlags_EnterReturnsTrue);
    ImGui::SameLine();
    ImGui::BeginDisabled(pw[0] == 0);
    if((ImGui::Button("Set") || enter) && pw[0] != 0) {
        bb::rmt::PairingKey key = bb::rmt::PairingKey::fromPassword(pw);
        saveKey(o.keyFile, key);
        link.setPairingKey(key);
        memset(pw, 0, sizeof pw);
    }
    ImGui::EndDisabled();
    if(ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("Remotes and Monaco Deck need this password to pair.\nPairings made before keep working.");
}

static void drivePanel(SimLink& link, const SimSnapshot& s, const AppOptions& o, bool& camFollow);

// Side and front elevations: the model in orthographic cutaway views (shell links cut open, inside links shown),
// fixed to the droid -- e.g. BB-8's counterweight swinging inside the ball. Ground ticks every 0.25 m move with
// the distance driven.
static bool g_showElevations = true;
static void drawElevation(ImDrawList* dl, DroidView& droid, ImVec2 p0, ImVec2 size, bool side, std::map<std::string, float> joints,
                          float modelY, float groundY, float travelled) {
    ImVec2 p1(p0.x + size.x, p0.y + size.y);
    dl->AddRectFilled(p0, p1, IM_COL32(22, 27, 35, 235), 8);
    dl->AddRect(p0, p1, IM_COL32(60, 70, 86, 255), 8);
    dl->PushClipRect(ImVec2(p0.x + 1, p0.y + 1), ImVec2(p1.x - 1, p1.y - 1), true);
    joints["base_x"] = joints["base_y"] = joints["base_yaw"] = 0;   // fixed to the droid
    float height = std::max(0.2f, droid.urdfHeight() + (modelY - groundY));
    float top = modelY + droid.urdfHeight();
    float ppm = std::min((size.y - px(56)) / height, size.x * 0.8f / height);   // pixels per metre
    DroidView::Camera cam;
    cam.ortho = true; cam.cutaway = true; cam.elevation = 0;
    cam.azimuth = side ? 0 : 90;   // from the droid's right (forward to the right), from the front (its right on the left)
    cam.targetY = (top + groundY) / 2;
    ImVec2 c(p0.x + size.x / 2, p0.y + px(26) + (size.y - px(26) - px(20)) / 2);
    // the ground, with ticks every 0.25 m (labels every metre) moving under the droid in the side view
    float gy = c.y + (cam.targetY - groundY) * ppm;
    dl->AddLine(ImVec2(p0.x, gy), ImVec2(p1.x, gy), IM_COL32(150, 160, 175, 255), 1.5f);
    float span = size.x / ppm / 2 + 0.3f, off = side ? travelled : 0;
    for(int k = (int)floorf((off - span) / 0.25f); k <= (int)ceilf((off + span) / 0.25f); k++) {
        float x = c.x + (k * 0.25f - off) * ppm;
        bool major = k % 4 == 0;
        dl->AddLine(ImVec2(x, gy), ImVec2(x, gy + (major ? 9 : 5)), IM_COL32(120, 130, 145, 255), 1);
        if(major && side) { char b[16]; snprintf(b, sizeof b, "%d m", k / 4); dl->AddText(ImVec2(x + 3, gy + 2), ui::MUTED, b); }
    }
    droid.drawURDF(dl, c, ppm, cam, joints, modelY);
    dl->AddText(ImVec2(p0.x + px(10), p0.y + px(6)), ui::MUTED, side ? "Side (from the right, forward ->)" : "Front (its right <-)");
    dl->PopClipRect();
}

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
static void courseScene(const simcore::Course& course, double seesawAngle, const std::vector<bool>& hit, std::vector<DroidView::SceneTri>& out) {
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
    float w = std::min(px(380), io.DisplaySize.x * 0.6f);
    ImGui::SetNextWindowPos(ImVec2(io.DisplaySize.x - w - px(12), px(12)));
    ImGui::SetNextWindowSize(ImVec2(w, io.DisplaySize.y - px(24)));
    std::string title = std::string(link.plugin().api().title) + " Simulator";
    ImGui::Begin(title.c_str(), nullptr, ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse);
    if(!ImGui::BeginTabBar("tabs")) { ImGui::End(); return; }
    static bool first = true;   // --tab: selected once, at the start
    auto flags = [&](const char* key) { return first && o.tab == key ? ImGuiTabItemFlags_SetSelected : 0; };
    if(ImGui::BeginTabItem("Drive", nullptr, flags("drive"))) { drivePanel(link, s, o, camFollow); ImGui::EndTabItem(); }
    if(ImGui::BeginTabItem("Droid parameters", nullptr, flags("droid"))) { droidParametersPanel(link); ImGui::EndTabItem(); }
    if(ImGui::BeginTabItem("Physics", nullptr, flags("physics"))) { physicsPanel(link); ImGui::EndTabItem(); }
    first = false;
    ImGui::EndTabBar();
    ImGui::End();
}

// On-screen sticks, as in the browser simulations. Left: the inputs on A/D (x) and W/S (y), right: the arrows (x:
// left / right, y: up / down). Dragged, a stick sets its inputs directly (full deflection = the droid's full input; the
// plugins scale head inputs to the servo ranges while no remote sends); released, it springs back unless "Hold sticks".
struct StickPad { float x = 0, y = 0; bool active = false; };
static StickPad g_pads[2];
static bool g_padHold = false;

//! Which pad axis an input's key belongs to: pad 0/1, axis 0 = x / 1 = y; false if none
static bool padAxis(int key, int& pad, int& axis) {
    switch(key & ~BBSIM_KEY_INVERT) {
    case BBSIM_KEY_AD: pad = 0; axis = 0; return true;
    case BBSIM_KEY_WS: pad = 0; axis = 1; return true;
    case BBSIM_KEY_LEFTRIGHT: pad = 1; axis = 0; return true;
    case BBSIM_KEY_UPDOWN: pad = 1; axis = 1; return true;
    default: return false;
    }
}

static void stickPad(const char* id, StickPad& p, float size, const std::string& caption) {
    ImGui::BeginGroup();
    ImVec2 p0 = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton(id, ImVec2(size, size));
    float rad = size / 2;
    ImVec2 c(p0.x + rad, p0.y + rad);
    p.active = ImGui::IsItemActive();
    if(p.active) {
        ImVec2 m = ImGui::GetIO().MousePos;
        float x = (m.x - c.x) / (rad * 0.8f), y = -(m.y - c.y) / (rad * 0.8f);
        float len = sqrtf(x * x + y * y);
        if(len > 1) { x /= len; y /= len; }
        // circle -> square: stretch radially so the circle's edge maps to the square's (45 deg gives 1 / 1)
        float mx = std::max(fabsf(x), fabsf(y)), f = mx > 1e-6f ? sqrtf(x * x + y * y) / mx : 1;
        p.x = std::max(-1.0f, std::min(1.0f, x * f)); p.y = std::max(-1.0f, std::min(1.0f, y * f));
    } else if(!g_padHold) p.x = p.y = 0;
    ImDrawList* dl = ImGui::GetWindowDrawList();
    dl->AddCircleFilled(c, rad, ui::PANEL2, 48);
    dl->AddCircle(c, rad, ui::BORDER, 48, 1.5f);
    dl->AddCircle(c, rad * 0.8f, ui::BORDER, 48, 1);
    dl->AddLine(ImVec2(c.x, c.y - rad * 0.85f), ImVec2(c.x, c.y + rad * 0.85f), ui::BORDER);
    dl->AddLine(ImVec2(c.x - rad * 0.85f, c.y), ImVec2(c.x + rad * 0.85f, c.y), ui::BORDER);
    // the knob where the stick points (square -> circle back for drawing)
    float kx = p.x, ky = p.y, mx = std::max(fabsf(kx), fabsf(ky)), l = sqrtf(kx * kx + ky * ky);
    if(l > 1e-6f) { kx *= mx / l; ky *= mx / l; }
    bool on = p.active || p.x != 0 || p.y != 0;
    dl->AddCircleFilled(ImVec2(c.x + kx * rad * 0.8f, c.y - ky * rad * 0.8f), rad * 0.16f, on ? ui::ACCENT : ui::MUTED, 24);
    ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + size);
    ImGui::TextColored(ImColor(ui::MUTED), "%s", caption.c_str());
    ImGui::PopTextWrapPos();
    ImGui::EndGroup();
}

static void stickPads(const BBSimPlugin& api, const SimSnapshot& s) {
    std::string cap[2][2];   // [pad][axis]: input names and values
    bool any[2] = {false, false};
    for(int i = 0; i < api.numInputs; i++) {
        int pad, axis;
        if(!padAxis(api.inputs[i].key, pad, axis)) continue;
        any[pad] = true;
        char b[64];
        snprintf(b, sizeof b, "%s %+.2f", api.inputs[i].name, i < (int)s.inputs.size() ? s.inputs[i] : 0.0);
        cap[pad][axis] += (cap[pad][axis].empty() ? "" : ", ") + std::string(b);
    }
    if(!any[0] && !any[1]) return;
    if(s.remoteLive) ImGui::TextColored(ImColor(ui::MUTED), "Sticks: the remote drives");
    float gap = px(24), size = std::min(px(120), (ImGui::GetContentRegionAvail().x - gap) / 2);
    float x0 = ImGui::GetCursorPosX() + (ImGui::GetContentRegionAvail().x - 2 * size - gap) / 2;
    for(int k = 0; k < 2; k++) {
        if(k == 1) ImGui::SameLine(x0 + size + gap); else ImGui::SetCursorPosX(x0);
        std::string c = cap[k][1] + (cap[k][1].empty() || cap[k][0].empty() ? "" : "\n") + cap[k][0];
        stickPad(k == 0 ? "##padL" : "##padR", g_pads[k], size, any[k] ? c : "-");
    }
    ImGui::Checkbox("Hold sticks", &g_padHold);
    if(ImGui::IsItemHovered()) ImGui::SetTooltip("Released, the sticks stay where they are (a key on that axis takes over and centres it)");
}

static void drivePanel(SimLink& link, const SimSnapshot& s, const AppOptions& o, bool& camFollow) {
    ImGui::SeparatorText("Connection");
    if(!s.error.empty()) ImGui::TextColored(ImColor(ui::WARN), "%s", s.error.c_str());
    else if(!s.ready) ImGui::TextColored(ImColor(ui::MUTED), "Starting...");
    else {
        ImGui::Text("\"%s\" on %s", o.sim.name.c_str(), s.transport.c_str());
        if(s.paired.empty()) ImGui::TextColored(ImColor(ui::MUTED), "Not paired: search for \"%s\" from a remote\nor Monaco Deck, and pair.", o.sim.name.c_str());
        else {
            std::string names;
            for(auto& n: s.paired) names += (names.empty() ? "" : ", ") + n;
            ImGui::Text("Paired with %s", names.c_str());
        }
        if(s.remoteLive) ImGui::TextColored(ImColor(ui::OK), "Remote drives: %.0f packets/s", s.packetRate);
        else ImGui::TextColored(ImColor(ui::MUTED), "No remote sending: sticks and keyboard drive");
    }
    passwordField(link, s, o);

    const BBSimPlugin& api = link.plugin().api();
    ImGui::SeparatorText("Drive");
    bool on = s.driveOn;
    if(ImGui::Checkbox("Drive on", &on)) link.setDriveOn(on);
    ImGui::SameLine();
    if(ImGui::Button(s.paused ? "Resume" : "Pause")) link.setPaused(!s.paused);
    ImGui::SameLine();
    if(ImGui::Button("Reset")) link.reset();
    stickPads(api, s);
    for(int i = 0; i < api.numParams; i++) if(api.params[i].kind == BBSIM_CONTROL) pluginParam(link, i);
    static const double scales[] = {1, 0.5, 0.25, 0.1, 2, 5, 10};
    static const char* scaleNames[] = {"Real time", "0.5x", "0.25x", "0.1x", "2x", "5x", "10x (e.g. autotune)"};
    const int nScales = sizeof(scales) / sizeof(scales[0]);
    int sc = 0;
    for(int i = 0; i < nScales; i++) if(fabs(s.timeScale - scales[i]) < 1e-6) sc = i;
    ImGui::SetNextItemWidth(-px(90));
    if(ImGui::Combo("Speed", &sc, scaleNames, nScales)) link.setTimeScale(scales[sc]);
    ImGui::Checkbox("Camera follows", &camFollow);
    ImGui::SameLine();
    ImGui::Checkbox("Side and front views (V)", &g_showElevations);
    bool course = s.course;
    if(ImGui::Checkbox("Obstacle course", &course)) link.setCourse(course);
    if(ImGui::IsItemHovered()) ImGui::SetTooltip("Slalom, ramps at 5 / 10 / 12.5 / 15 %%, a seesaw -- straight ahead (resets the droid)");

    ImGui::SeparatorText("Droid");
    if(ImGui::BeginTable("readout", 2, ImGuiTableFlags_SizingStretchProp)) {
        for(const auto& r: s.readouts) row(r.first.c_str(), "%s", r.second.c_str());
        if(s.course) row("Cones hit", "%d of %zu", s.conesHit, s.coneHit.size());
        row("Time", "%.1f s", s.state.t);
        ImGui::EndTable();
    }
    ImGui::SeparatorText(api.plotTitle ? api.plotTitle : "Plot");
    plotPanel(api, s, px(120));
    ImGui::Spacing();
    ImGui::TextColored(ImColor(ui::MUTED), "%s, Space pause,\nR reset. Drag to turn the camera, scroll to zoom.\nCtrl + / Ctrl -: larger / smaller text.", api.keyHelp ? api.keyHelp : "");
}

// A channel's value by name from a snapshot (0 if the plugin has no such channel)
static double channelValue(const simcore::SimPlugin& plugin, const SimSnapshot& s, const char* name) {
    int i = plugin.channelIndex(name);
    return i >= 0 && i < (int)s.channels.size() ? s.channels[i] : 0;
}

int main(int argc, char** argv) {
    setvbuf(stdout, nullptr, _IOLBF, 0);
    if(wantsHelp(argc, argv)) { usage(); return 0; }
    AppOptions opt;
    if(!parseArgs(argc, argv, opt)) return 1;
    // the droid plugin (before entering the data directory: it's found relative to the program)
    std::string err;
    std::unique_ptr<simcore::SimPlugin> plugin = simcore::SimPlugin::load(opt.droid, argv[0], err);
    if(!plugin) {
        fprintf(stderr, "%s\n", err.c_str());
        std::vector<std::string> ids = simcore::SimPlugin::available(argv[0]);
        if(!ids.empty()) { fprintf(stderr, "Droids available:"); for(auto& id: ids) fprintf(stderr, " %s", id.c_str()); fprintf(stderr, "\n"); }
        return 1;
    }
    const BBSimPlugin& api = plugin->api();
    if(opt.sim.name.empty()) opt.sim.name = api.defaultName;
    printf("Droid: %s (%s)\n", api.title, plugin->path().c_str());
    enterDataDir(opt);
    if(opt.headless) return runHeadless(opt, *plugin);

    if(!SDL_Init(SDL_INIT_VIDEO)) { fprintf(stderr, "SDL_Init: %s\n", SDL_GetError()); return 1; }
    std::string windowTitle = std::string("Monaco Simulator -- ") + api.title;
    SDL_Window* window = SDL_CreateWindow(windowTitle.c_str(), 1400, 860, SDL_WINDOW_RESIZABLE | SDL_WINDOW_HIGH_PIXEL_DENSITY);
    if(window == nullptr) { fprintf(stderr, "SDL_CreateWindow: %s\n", SDL_GetError()); return 1; }
    appicon::setWindowIcon(window);
    g_displayScale = displayScale(window);
    loadZoom();
    if(g_displayScale != 1) {   // the window as large as at 100%, if the screen has room for it
        SDL_Rect area;
        int w = int(1400 * g_displayScale), h = int(860 * g_displayScale);
        if(SDL_GetDisplayUsableBounds(SDL_GetDisplayForWindow(window), &area)) { w = std::min(w, area.w - 40); h = std::min(h, area.h - 80); }
        SDL_SetWindowSize(window, w, h);
        SDL_SetWindowPosition(window, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED);
    }
    SDL_Renderer* renderer = SDL_CreateRenderer(window, nullptr);
    if(renderer == nullptr) { fprintf(stderr, "SDL_CreateRenderer: %s\n", SDL_GetError()); return 1; }
    SDL_SetRenderVSync(renderer, 1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    applyUiScale();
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
        std::string path = !opt.urdf.empty() ? opt.urdf : findDroidModel(api.modelName, "models");
        std::string err;
        if(path.empty()) modelStatus = std::string("No model \"") + api.modelName + "\" found";
        else if(!droid.loadURDF(path, err, droidModelColors(path, "models"))) modelStatus = err;
        if(droid.isURDF()) printf("Model: %s\n", path.c_str());
    }
    if(!droid.loaded()) droid.loadSimpleDO();
    if(!modelStatus.empty()) fprintf(stderr, "%s -- showing the simple D-O\n", modelStatus.c_str());

    SimLink link(*plugin);
    simparams::registerDroidParameters(link);
    simtelemetry::registerChannels(link);
    simparams::loadPhysics(link, simparams::physicsFile(link));
    link.start(opt.sim);
    if(opt.course) link.setCourse(true);
    ModelAnimator animator;
    if(droid.isURDF()) animator.setModel(&droid.urdf());
    simcore::Course courseGeometry;                  // for drawing (the simulation thread has its own)
    std::vector<DroidView::SceneTri> scene;

    DroidView::Camera cam;
    cam.elevation = 16; cam.distance = api.cameraDistance > 0 ? (float)api.cameraDistance : 1.3f;
    float camOffset = opt.camOffset;   // degrees from straight behind (follow mode)
    bool camFollow = true;
    std::vector<double> local(api.numInputs, 0);
    unsigned long appStart = millis(), lastFrame = millis();
    bool done = false, screenshotDone = opt.screenshot.empty();
    while(!done) {
        if(opt.seconds > 0 && millis() - appStart > opt.seconds * 1000) done = true;
        SDL_Event e;
        while(SDL_PollEvent(&e)) {
            ImGui_ImplSDL3_ProcessEvent(&e);
            if(e.type == SDL_EVENT_QUIT) done = true;
            if(e.type == SDL_EVENT_WINDOW_DISPLAY_SCALE_CHANGED) { g_displayScale = displayScale(window); applyUiScale(); }
            if(e.type == SDL_EVENT_KEY_DOWN && (e.key.mod & (SDL_KMOD_CTRL | SDL_KMOD_GUI))) {   // zoom: Ctrl (Cmd) + - 0
                float z = g_zoom;
                if(e.key.key == SDLK_EQUALS || e.key.key == SDLK_PLUS || e.key.key == SDLK_KP_PLUS) z = std::min(3.0f, z * 1.25f);
                if(e.key.key == SDLK_MINUS || e.key.key == SDLK_KP_MINUS) z = std::max(0.5f, z / 1.25f);
                if(e.key.key == SDLK_0 || e.key.key == SDLK_KP_0) z = 1;
                if(z != g_zoom) { g_zoom = z; applyUiScale(); saveZoom(); }
            }
            if(e.type == SDL_EVENT_KEY_DOWN && !e.key.repeat && !io.WantTextInput) {   // (not while typing a value)
                SimSnapshot s = link.snapshot();
                if(e.key.scancode == SDL_SCANCODE_SPACE) link.setPaused(!s.paused);
                if(e.key.scancode == SDL_SCANCODE_R) link.reset();
                if(e.key.scancode == SDL_SCANCODE_V && !io.WantTextInput) g_showElevations = !g_showElevations;
            }
        }
        float dt = (millis() - lastFrame) / 1000.0f;
        lastFrame = millis();

        // Keyboard: the plugin's keyboard inputs ramp towards the keys' value, back to 0 when released. A dragged (or
        // held) on-screen stick sets its inputs directly; a key on the same axis takes over and centres the stick.
        const bool* keys = SDL_GetKeyboardState(nullptr);
        for(int i = 0; i < api.numInputs; i++) {
            const BBSimInput& in = api.inputs[i];
            SDL_Scancode pos, neg;
            int axis = in.key & ~BBSIM_KEY_INVERT;
            if(axis == BBSIM_KEY_WS) { pos = SDL_SCANCODE_W; neg = SDL_SCANCODE_S; }
            else if(axis == BBSIM_KEY_AD) { pos = SDL_SCANCODE_D; neg = SDL_SCANCODE_A; }
            else if(axis == BBSIM_KEY_QE) { pos = SDL_SCANCODE_E; neg = SDL_SCANCODE_Q; }
            else if(axis == BBSIM_KEY_UPDOWN) { pos = SDL_SCANCODE_UP; neg = SDL_SCANCODE_DOWN; }
            else if(axis == BBSIM_KEY_LEFTRIGHT) { pos = SDL_SCANCODE_RIGHT; neg = SDL_SCANCODE_LEFT; }
            else if(axis == BBSIM_KEY_ZX) { pos = SDL_SCANCODE_X; neg = SDL_SCANCODE_Z; }
            else continue;
            if(in.key & BBSIM_KEY_INVERT) std::swap(pos, neg);
            // keeps driving while sliders are used -- only typing into a field takes the keys
            bool pressed = !io.WantTextInput && (keys[pos] || keys[neg]);
            double goal = io.WantTextInput ? 0 : (keys[pos] ? 1 : 0) - (keys[neg] ? 1 : 0);
            int pad, padAx;
            if(padAxis(in.key, pad, padAx)) {
                StickPad& sp = g_pads[pad];
                float& v = padAx ? sp.y : sp.x;
                if(pressed) v = 0;
                else if(sp.active || v != 0) { local[i] = (in.key & BBSIM_KEY_INVERT ? -1 : 1) * v; continue; }
            }
            double d = goal - local[i], mx = in.keyRate * dt;
            local[i] += std::max(-mx, std::min(mx, d));
        }
        link.setLocalInputs(local);

        SimSnapshot s = link.snapshot();
        const BBSimState& st = s.state;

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
        if(camFollow) cam.azimuth = (float)(atan2(-cos(st.yaw), -sin(st.yaw)) * 180 / M_PI) + camOffset;
        else cam.azimuth = 40 + camOffset;

        ImDrawList* bg = ImGui::GetBackgroundDrawList();
        ImVec2 ds = io.DisplaySize;
        bg->AddRectFilled(ImVec2(0, 0), ds, ui::BG);
        float viewW = ds.x - std::min(px(380), ds.x * 0.6f) - px(24);
        ImVec2 center(viewW / 2, ds.y * (g_showElevations && droid.isURDF() ? 0.40f : 0.55f));
        float focal = std::min(viewW, ds.y) * 1.1f;
        float lift = (float)s.groundHeight, h0 = (float)st.modelHeight;
        if(s.course) { courseScene(courseGeometry, s.seesawAngle, s.coneHit, scene); droid.setScene(&scene, (float)st.x, lift + h0, (float)st.z); }
        else droid.setScene(nullptr, 0, 0, 0);
        if(droid.isURDF()) {
            // the model's joints from the simulation's own telemetry channels, through the model's bindings --
            // exactly what a transmitter does with the stream
            std::map<std::string, float> channels;
            for(int i = 0; i < api.numChannels && i < (int)s.channels.size(); i++) channels[plugin->channelName(i)] = (float)s.channels[i];
            ModelAnimator::Base base;
            base.valid = true; base.speed = (float)st.telSpeed; base.pitch = (float)st.telPitch; base.roll = (float)st.telRoll;
            base.heading = (float)st.telHeading;
            animator.update(dt, channels, base);
            std::map<std::string, float> joints = animator.joints();
            joints["base_x"] = joints["base_y"] = 0;   // the camera follows: the ground moves under the droid
            // on the course, the world moves down under the droid as it climbs (the camera stays with the droid)
            DroidView::drawGround(bg, center, focal, cam, -h0 - lift, animator.positionX(), -animator.positionY(), &s.trail);
            droid.drawURDF(bg, center, focal, cam, joints, -h0);
            if(g_showElevations) {
                // the distance driven, for the side view's ground ticks (restarts with the simulation)
                static double travelled = 0, lastT = 0;
                if(st.t < lastT) travelled = 0;
                travelled += st.speed * (st.t - lastT);
                lastT = st.t;
                float w = std::min(px(360), (viewW - px(36)) / 2), h = std::min(w * 0.85f, ds.y * 0.42f);
                for(int k = 0; k < 2; k++)
                    drawElevation(bg, droid, ImVec2(px(12) + k * (w + px(12)), ds.y - h - px(12)), ImVec2(w, h), k == 0, joints, -h0, -h0 - lift, (float)travelled);
            }
        } else {
            // the simple D-O (or an unarticulated model), posed from D-O's channels
            auto ch = [&](const char* n) { return channelValue(*plugin, s, n); };
            const double R2D = 180 / M_PI;
            double th = -ch("body.pitch");
            DroidView::Pose pose;
            pose.yaw = (float)(st.yaw * R2D);
            pose.bodyTilt = (float)(th * R2D);
            pose.neckTilt = (float)((ch("body.neck_rel") - th) * R2D);
            pose.wheelAngle = (float)ch("drive.wheelL_ang");
            pose.wheelAngleR = (float)ch("drive.wheelR_ang");
            pose.headPitch = (float)(-ch("head.pitch_goal") * R2D); pose.headHeading = (float)(ch("head.heading_goal") * R2D);
            pose.headRoll = (float)(ch("head.roll_goal") * R2D);
            DroidView::drawGround(bg, center, focal, cam, -h0 - lift, (float)st.x, (float)st.z, &s.trail);
            droid.draw(bg, center, focal, cam, pose);
        }
        if(s.paused) bg->AddText(ImVec2(px(24), px(20)), ui::ACCENT, "Paused (Space)");
        else if(s.timeScale != 1) { char b[40]; snprintf(b, sizeof b, "%s: %.2gx", s.timeScale < 1 ? "Slow motion" : "Fast forward", s.timeScale); bg->AddText(ImVec2(px(24), px(20)), ui::ACCENT, b); }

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
