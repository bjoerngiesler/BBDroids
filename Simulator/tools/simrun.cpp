/*
  bbr_simrun -- runs a droid plugin without a window, a remote or real time: scripted inputs in, channels out, as
  fast as the CPU allows. For tuning and for comparing the simulation with recordings of the real droid.

    bbr_simrun <droid> --list                 the droid's inputs, parameters (with defaults and ranges) and channels
    bbr_simrun <droid> [options]
      --set <name>=<value>     a parameter (firmware or physics name), repeatable
      --params <file>          parameters from a file, one name=value per line (physics_<droid>.txt works)
      --inputs <file.csv>      the inputs over time: a header "t,<input>,<input>,..." (optionally a column "drive"
                               with 0/1), then rows; each row holds until the next. Values as the remote's mixes
                               give them ([-1, 1]). Without: everything 0, standing still.
      --seconds <s>            how long (default: the last row of the inputs + 1 s, or 10 s)
      --dt <s>                 output interval (default 0.01, a multiple of 0.001)
      --channels <a,b,...>     the channels to write ("group.name"; default: all)
      --course                 on the obstacle course
      -o <file.csv>            write here (default: stdout)

  <droid>: an id from the droids folder next to the program (do, bb8) or a plugin file.
*/
#include "SimPlugin.h"
#include "Course.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace simcore;

static const char* kindName(int k) { return k == BBSIM_FIRMWARE ? "firmware" : k == BBSIM_PHYSICS ? "physics" : "control"; }
static const char* typeName(int t) {
    switch(t) { case BBSIM_BOOL: return "bool"; case BBSIM_CHOICE: return "choice"; case BBSIM_SIGN: return "sign"; case BBSIM_INT: return "int"; }
    return "float";
}

static bool validName(const char* n) {
    size_t len = strlen(n);
    if(len == 0 || len > 17) return false;
    for(const char* p = n; *p; p++) if(!(isalnum((unsigned char)*p) || *p == '_')) return false;
    return true;
}

static int list(const SimPlugin& plugin) {
    const BBSimPlugin& a = plugin.api();
    printf("%s (%s): model %s, droid type %d, remotes see \"%s\"\n\nInputs (default mix axis):\n", a.title, plugin.path().c_str(), a.modelName, a.droidType, a.defaultName);
    for(int i = 0; i < a.numInputs; i++) printf("  %-12s axis %d\n", a.inputs[i].name, a.inputs[i].axis);
    printf("\nParameters (kind, type, default, range):\n");
    int bad = 0;
    for(int i = 0; i < a.numParams; i++) {
        const BBSimParam& p = a.params[i];
        bool ok = p.kind != BBSIM_FIRMWARE || validName(p.name);
        if(!ok) bad++;
        printf("  %-20s %-8s %-6s %10g  [%g, %g] %s%s%s\n", p.name, kindName(p.kind), typeName(p.type), p.def, p.min, p.max, p.unit,
               p.simulated ? "" : "  (not simulated)", ok ? "" : "  ** not a valid registry name");
    }
    printf("\nChannels:\n");
    for(int i = 0; i < a.numChannels; i++) printf("  %s\n", plugin.channelName(i).c_str());
    return bad ? 1 : 0;
}

static std::vector<std::string> split(const std::string& s, char sep) {
    std::vector<std::string> out;
    std::stringstream ss(s);
    std::string x;
    while(std::getline(ss, x, sep)) out.push_back(x);
    return out;
}

static bool applySetting(SimInstance& s, const std::string& kv) {
    size_t eq = kv.find('=');
    if(eq == std::string::npos) { fprintf(stderr, "Expected name=value: %s\n", kv.c_str()); return false; }
    std::string name = kv.substr(0, eq);
    while(!name.empty() && isspace((unsigned char)name.back())) name.pop_back();
    if(!s.setParam(name, atof(kv.c_str() + eq + 1))) { fprintf(stderr, "No parameter %s (--list shows them)\n", name.c_str()); return false; }
    return true;
}

static void gradient(void* ctx, double x, double z, double* gx, double* gz) { static_cast<Course*>(ctx)->gradientAt(x, z, *gx, *gz); }

int main(int argc, char** argv) {
    if(argc < 2 || !strcmp(argv[1], "--help") || !strcmp(argv[1], "-h")) {
        printf("Usage: bbr_simrun <droid> --list | [--set name=value] [--params file] [--inputs file.csv] [--seconds s] [--dt s]\n"
               "                  [--channels a,b,...] [--course] [-o file.csv]\n");
        std::vector<std::string> ids = SimPlugin::available(argv[0]);
        if(!ids.empty()) { printf("Droids:"); for(auto& id: ids) printf(" %s", id.c_str()); printf("\n"); }
        return argc < 2 ? 1 : 0;
    }
    std::string err;
    auto plugin = SimPlugin::load(argv[1], argv[0], err);
    if(!plugin) { fprintf(stderr, "%s\n", err.c_str()); return 1; }
    const BBSimPlugin& api = plugin->api();

    SimInstance sim(*plugin);
    std::vector<std::string> settings;
    std::string inputsFile, outFile, channelList;
    double seconds = 0, dt = 0.01;
    bool course = false;
    for(int i = 2; i < argc; i++) {
        std::string a = argv[i];
        auto next = [&]() -> std::string { if(i + 1 >= argc) { fprintf(stderr, "%s needs a value\n", a.c_str()); exit(1); } return argv[++i]; };
        if(a == "--list") return list(*plugin);
        else if(a == "--set") settings.push_back(next());
        else if(a == "--params") {
            std::ifstream f(next());
            if(!f) { fprintf(stderr, "Can't read %s\n", argv[i]); return 1; }
            for(std::string line; std::getline(f, line);) if(!line.empty() && line[0] != '#' && line.find('=') != std::string::npos) settings.push_back(line);
        }
        else if(a == "--inputs") inputsFile = next();
        else if(a == "--seconds") seconds = atof(next().c_str());
        else if(a == "--dt") dt = atof(next().c_str());
        else if(a == "--channels") channelList = next();
        else if(a == "--course") course = true;
        else if(a == "-o") outFile = next();
        else { fprintf(stderr, "Unknown option %s\n", a.c_str()); return 1; }
    }
    for(const auto& kv: settings) if(!applySetting(sim, kv)) return 1;
    sim.reset();   // start clean with the parameters (filters are set up from them)
    Course theCourse;
    if(course) sim.setTerrain(gradient, &theCourse);

    // inputs: rows of (t, values), holding until the next row
    struct Row { double t; std::vector<double> v; int drive; };
    std::vector<Row> rows;
    if(!inputsFile.empty()) {
        std::ifstream f(inputsFile);
        if(!f) { fprintf(stderr, "Can't read %s\n", inputsFile.c_str()); return 1; }
        std::string line;
        std::getline(f, line);
        std::vector<std::string> header = split(line, ',');
        std::vector<int> map;   // column -> input index, -2 = drive, -3 = t
        for(size_t c = 0; c < header.size(); c++) {
            std::string h = header[c];
            while(!h.empty() && isspace((unsigned char)h.back())) h.pop_back();
            if(c == 0) map.push_back(-3);
            else if(h == "drive") map.push_back(-2);
            else {
                int idx = plugin->inputIndex(h);
                if(idx < 0) { fprintf(stderr, "%s: no input \"%s\" (--list shows them)\n", inputsFile.c_str(), h.c_str()); return 1; }
                map.push_back(idx);
            }
        }
        while(std::getline(f, line)) {
            if(line.empty() || line[0] == '#') continue;
            std::vector<std::string> cells = split(line, ',');
            Row r{0, std::vector<double>(api.numInputs, 0), -1};
            if(!rows.empty()) { r.v = rows.back().v; }
            for(size_t c = 0; c < cells.size() && c < map.size(); c++) {
                double v = atof(cells[c].c_str());
                if(map[c] == -3) r.t = v; else if(map[c] == -2) r.drive = v != 0; else r.v[map[c]] = v;
            }
            rows.push_back(r);
        }
    }
    if(seconds <= 0) seconds = rows.empty() ? 10 : rows.back().t + 1;
    long stepMs = std::max(1L, lround(dt * 1000));

    std::vector<int> channels;
    if(channelList.empty()) for(int i = 0; i < api.numChannels; i++) channels.push_back(i);
    else for(const auto& n: split(channelList, ',')) {
        int i = plugin->channelIndex(n);
        if(i < 0) { fprintf(stderr, "No channel %s (--list shows them)\n", n.c_str()); return 1; }
        channels.push_back(i);
    }

    FILE* out = outFile.empty() ? stdout : fopen(outFile.c_str(), "w");
    if(out == nullptr) { fprintf(stderr, "Can't write %s\n", outFile.c_str()); return 1; }
    fprintf(out, "t");
    for(int c: channels) fprintf(out, ",%s", plugin->channelName(c).c_str());
    fprintf(out, "\n");
    std::vector<double> in(api.numInputs, 0);
    size_t row = 0;
    long totalMs = lround(seconds * 1000);
    for(long ms = 0; ms <= totalMs; ms += stepMs) {
        double t = ms / 1000.0;
        if(ms > 0) sim.advance(stepMs / 1000.0);
        fprintf(out, "%.3f", t);
        const std::vector<double>& ch = sim.channels();
        for(int c: channels) fprintf(out, ",%.6g", ch[c]);
        fprintf(out, "\n");
        if(course) { BBSimState st = sim.state(); theCourse.update(stepMs / 1000.0, st.x, st.z, st.mass); }
        // the inputs for the next interval
        while(row < rows.size() && rows[row].t <= t + 1e-9) {
            in = rows[row].v;
            if(rows[row].drive >= 0) sim.setDriveOn(rows[row].drive != 0);
            row++;
        }
        sim.setInputs(in, true);
    }
    if(out != stdout) fclose(out);
    return 0;
}
