// Runs the scripted inputs of reference/bb8_scenario.js through the C++ port (BB8Sim) and compares the state every
// 0.1 s with the CSV that reference/bb8_scenario.js produced from the browser simulation's core.
//   bb8sim_check [flat|autopos|course] expected.csv    exit code 0 if all values match within tolerance
//   bb8sim_check [flat|autopos|course] --print         prints the C++ results in the same CSV format
#include "BB8Sim.h"
#include "Course.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace bb8sim;

// [from t, vel, roll, headP, headR, headHeld, driveOn] -- as in reference/bb8_scenario.js
static const std::vector<std::vector<double>> STEPS = {
    {0.0, 0, 0, 0, 0, 1, 1},
    {1.0, 1, 0, 0, 0, 1, 1},
    {3.0, 0, 0, 0, 0, 1, 1},
    {4.5, 0.5, 0.5, 0, 0, 1, 1},
    {6.0, 0, 0, 30, 15, 1, 1},
    {7.0, -0.5, 0, 30, 15, 0, 1},
    {8.5, 0, 0, 0, 0, 1, 0},
    {9.0, 0.3, -0.4, 0, 0, 1, 1},
};
static const std::vector<std::vector<double>> COURSE_STEPS = {{0.0, 0, 0, 0, 0, 1, 1}, {0.5, 0.5, 0, 0, 0, 1, 1}};

int main(int argc, char** argv) {
    std::string variant = argc > 1 ? argv[1] : "flat";
    const char* file = argc > 2 ? argv[2] : "test/expected_bb8.csv";
    bool print = !strcmp(file, "--print");
    Params p;
    if(variant == "autopos") {
        p.driveMode = MODE_AUTOPOS; p.rollShaper = 2; p.rollShaperT = 2.3; p.domeWorldMax = 10; p.inclineX = 3; p.rollKpReturn = 1.2;
    }
    BB8Sim sim(p);
    simcore::Course course;
    bool withCourse = variant == "course";
    if(withCourse) sim.terrain = &course;
    const auto& steps = withCourse ? COURSE_STEPS : STEPS;
    const int N = withCourse ? 250 : 100;
    std::vector<std::vector<double>> rows;
    size_t step = 0;
    for(int i = 0; i <= N; i++) {
        double t = i * 0.1;
        while(step + 1 < steps.size() && steps[step + 1][0] <= t + 1e-9) step++;
        if(i > 0) {
            if(withCourse) for(int k = 0; k < 10; k++) { sim.advance(0.01); course.update(0.01, sim.wX, sim.wZ, sim.p.ms + sim.p.mp + sim.p.mh); }
            else sim.advance(0.1);
        }
        rows.push_back({sim.t, sim.pq[0], sim.pq[1], sim.pq[2], sim.pqd[0], sim.rq[0], sim.rq[1], sim.rq[2], sim.psi, sim.wX, sim.wZ,
                        sim.pwm, sim.tilt, sim.rollServo.pos, sim.domePServo.pos, sim.domeRServo.pos, (double)sim.driveState, sim.rollLoad});
        const auto& n = steps[step + 1 < steps.size() && steps[step + 1][0] <= t + 0.1 + 1e-9 ? step + 1 : step];
        sim.input.vel = n[1]; sim.input.roll = n[2]; sim.input.headP = n[3]; sim.input.headR = n[4];
        sim.input.headHeld = n[5] != 0; sim.input.driveOn = n[6] != 0;
    }
    static const char* cols[] = {"t", "px", "pth", "pal", "pxd", "ry", "rchi", "rzeta", "psi", "wX", "wZ", "pwm", "tilt", "rollServo", "domeP", "domeR", "state", "rollLoad"};
    const int NC = 18;
    if(print) {
        for(int c = 0; c < NC; c++) printf("%s%s", c ? "," : "", cols[c]);
        printf("\n");
        for(auto& r: rows) { for(int c = 0; c < NC; c++) printf("%s%.6f", c ? "," : "", r[c]); printf("\n"); }
        return 0;
    }
    std::ifstream f(file);
    if(!f) { fprintf(stderr, "Can't read %s\n", file); return 2; }
    std::string line;
    std::getline(f, line); // header
    // tolerance per column: the CSV has 6 decimals (3 for t and PWM, 4 for degrees, 5 for the load)
    static const double tol[NC] = {1e-3, 2e-5, 2e-5, 2e-5, 2e-5, 2e-5, 2e-5, 2e-5, 2e-5, 2e-5, 2e-5, 2e-2, 2e-3, 2e-3, 2e-3, 2e-3, 0, 2e-4};
    int bad = 0, n = 0;
    double worst[NC] = {0};
    for(size_t i = 0; i < rows.size() && std::getline(f, line); i++, n++) {
        std::stringstream ss(line);
        std::string cell;
        for(int c = 0; c < NC && std::getline(ss, cell, ','); c++) {
            double e = atof(cell.c_str()), d = fabs(rows[i][c] - e);
            if(d > worst[c]) worst[c] = d;
            if(d > tol[c]) {
                if(bad < 10) printf("t=%.1f %s: C++ %.6f, JS %.6f\n", rows[i][0], cols[c], rows[i][c], e);
                bad++;
            }
        }
    }
    bool ok = bad == 0 && n == (int)rows.size();
    printf("BB8Sim vs. bb8sim.js (%s): %d rows, largest differences:", variant.c_str(), n);
    for(int c = 1; c < NC; c++) printf(" %s %.1e", cols[c], worst[c]);
    printf("\n%s\n", ok ? "bb8sim check PASSED" : "bb8sim check FAILED");
    return ok ? 0 : 1;
}
