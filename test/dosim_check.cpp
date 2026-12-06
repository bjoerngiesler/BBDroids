// Runs the scripted inputs of reference/scenario.js through the C++ port (DOSim) and compares the state every
// 0.1 s with test/expected.csv, which reference/scenario.js produced from the browser simulation's core.
//   dosim_check [expected.csv]        exit code 0 if all values match within tolerance
//   dosim_check --print               prints the C++ results in the same CSV format
//   dosim_check --course expected_course.csv   25 s straight ahead over the obstacle course (slopes, seesaw)
#include "DOSim.h"
#include "Course.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

// [from t, vel, rot, lean, headP, headH, headR, driveOn] -- as in reference/scenario.js
static const double COURSE_STEPS[][8] = {{0.0, 0, 0, 0, 0, 0, 0, 1}, {0.5, 1, 0, 0, 0, 0, 0, 1}};
static const double STEPS[][8] = {
    {0.0, 0, 0, 0, 0, 0, 0, 1},
    {1.0, 1, 0, 0, 0, 0, 0, 1},
    {3.0, 0, 0, 0, 0, 0, 0, 1},
    {4.5, 0.5, 0.6, 0, 0, 0, 0, 1},
    {6.0, 0, 0, 0.5, 0, 0, 0, 1},
    {7.0, -0.7, -0.3, 0, 20, 30, 10, 1},
    {8.5, 0, 0, 0, 0, 0, 0, 0},
    {9.0, 0.3, 0, 0, 0, 0, 0, 1},
};
static const int NSTEPS = sizeof(STEPS) / sizeof(STEPS[0]);

int main(int argc, char** argv) {
    bool print = argc > 1 && !strcmp(argv[1], "--print");
    bool withCourse = argc > 1 && !strcmp(argv[1], "--course");
    if(withCourse) { argv++; argc--; }
    const double (*steps)[8] = withCourse ? COURSE_STEPS : STEPS;
    const int nsteps = withCourse ? 2 : NSTEPS;
    const int N = withCourse ? 250 : 100;
    std::vector<std::vector<double>> rows;
    dosim::DOSim sim;
    simcore::Course course;
    if(withCourse) sim.terrain = &course;
    int step = 0;
    for(int i = 0; i <= N; i++) {
        double t = i * 0.1;
        while(step + 1 < nsteps && steps[step + 1][0] <= t + 1e-9) step++;
        if(i > 0) {
            if(withCourse) for(int k = 0; k < 10; k++) { sim.advance(0.01); course.update(0.01, sim.wX, sim.wZ, sim.p.mw + sim.p.mc + sim.p.mHead); }
            else sim.advance(0.1);
        }
        rows.push_back({sim.t, sim.q[0], sim.q[1], sim.q[2], sim.qd[0], sim.psi, sim.wX, sim.wZ, sim.pwmL, sim.pwmR,
                        (double)sim.mode, sim.neckGoal, sim.headPitch, sim.headHeading});
        const double* n = steps[step + 1 < nsteps && steps[step + 1][0] <= t + 0.1 + 1e-9 ? step + 1 : step];
        sim.input.vel = n[1]; sim.input.rot = n[2]; sim.input.lean = n[3];
        sim.input.headP = n[4]; sim.input.headH = n[5]; sim.input.headR = n[6]; sim.input.driveOn = n[7] != 0;
    }
    static const char* cols[] = {"t", "x", "th", "phi", "xd", "psi", "wX", "wZ", "pwmL", "pwmR", "mode", "neckGoal", "headPitch", "headHeading"};
    const int NC = 14;
    if(print) {
        for(int c = 0; c < NC; c++) printf("%s%s", c ? "," : "", cols[c]);
        printf("\n");
        for(auto& r: rows) { for(int c = 0; c < NC; c++) printf("%s%.6f", c ? "," : "", r[c]); printf("\n"); }
        return 0;
    }
    std::ifstream f(argc > 1 ? argv[1] : "test/expected.csv");
    if(!f) { fprintf(stderr, "Can't read the expected values\n"); return 2; }
    std::string line;
    std::getline(f, line); // header
    // tolerance per column: the CSV has 6 decimals (3 for t and PWM, 4 for the angles in degrees)
    static const double tol[NC] = {1e-3, 2e-5, 2e-5, 2e-5, 2e-5, 2e-5, 2e-5, 2e-5, 2e-2, 2e-2, 0, 2e-3, 2e-3, 2e-3};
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
    printf("DOSim vs. dosim.js: %d rows, largest differences:", n);
    for(int c = 1; c < NC; c++) printf(" %s %.1e", cols[c], worst[c]);
    printf("\n%s\n", bad == 0 && n == (int)rows.size() ? "dosim check PASSED" : "dosim check FAILED");
    return bad == 0 && n == (int)rows.size() ? 0 : 1;
}
