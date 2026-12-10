// BoxSim against the MuJoCo study (BBDroids BoxDroid/sim, scripts/run.py; numbers from MuJoCo 3.2.7): the same
// scenarios through the C++ model, each compared with the MuJoCo result within a tolerance. The two models differ
// in their contacts (MuJoCo: a convex mesh, soft constraints; here: 8 corner spheres with springs), so they agree
// within a few percent, not exactly.
//   boxsim_check            run all, exit 1 if one is outside its tolerance
//   boxsim_check -v         also print the values
#include "BoxSim.h"

#include <cstdio>
#include <cstring>
#include <functional>
#include <string>

using namespace boxsim;

static bool verbose = false;
static int failures = 0;

static void check(const char* what, double got, double want, double tol, const char* unit) {
    bool ok = std::fabs(got - want) <= tol;
    if(!ok) failures++;
    if(verbose || !ok)
        printf("  %-44s %9.2f %-4s (MuJoCo %8.2f, +-%.2f) %s\n", what, got, unit, want, tol, ok ? "ok" : "FAILED");
}

static void checkRange(const char* what, double got, double lo, double hi, const char* unit) {
    bool ok = got >= lo && got <= hi;
    if(!ok) failures++;
    if(verbose || !ok) printf("  %-44s %9.2f %-4s (expected %.1f .. %.1f) %s\n", what, got, unit, lo, hi, ok ? "ok" : "FAILED");
}

// one move by a stick, then wait until the droid is idle again
static void move(BoxSim& s, double fwd, double side, double twist, double maxT = 15) {
    s.input.fwd = fwd; s.input.side = side; s.input.twist = twist;
    double t0 = s.t;
    while(s.phase == IDLE && s.t - t0 < 2) s.advance(0.001);
    s.input.fwd = s.input.side = s.input.twist = 0;
    while(s.phase != IDLE && s.t - t0 < maxT) s.advance(0.001);
}

static BoxSim make(double rpm, double brake, double mu) {
    BoxSim s;
    s.p.brakeTorque = brake; s.p.mu = mu; s.applyParams();
    s.fw.tumbleRpm = rpm;
    s.fw.respin = false;   // the MuJoCo study's controller
    s.reset();
    s.advance(0.5);   // settle on the floor
    return s;
}

static double threshold(double brake) {
    double lo = 1000, hi = 3500;
    for(int i = 0; i < 8; i++) {
        double mid = (lo + hi) / 2;
        BoxSim s = make(mid, brake, 0.9);
        double x0 = s.centreW().x;
        move(s, 1, 0, 0);
        if(s.centreW().x - x0 > 0.2) hi = mid; else lo = mid;
    }
    return hi;
}

int main(int argc, char** argv) {
    verbose = argc > 1 && !strcmp(argv[1], "-v");

    check("tumble threshold, brake 150 Nm", threshold(150), 2055, 120, "rpm");
    check("tumble threshold, brake 600 Nm", threshold(600), 1771, 100, "rpm");

    for(double mu: {0.9, 0.3}) {
        BoxSim s = make(2400, 150, mu);
        s.fw.twistRpm = 1600;
        double h0 = s.heading;
        move(s, 0, 0, -1);   // counter-clockwise, as the MuJoCo study's positive wheel speed
        char what[64]; snprintf(what, sizeof what, "twist 1600 rpm, mu %.1f", mu);
        // MuJoCo's default pyramidal friction cone gives only mu/sqrt(2) for the diagonal slip of a twist, and it
        // has no face contact (here: the face grid); at mu 0.3 the two effects don't cancel as at 0.9
        check(what, (s.heading - h0) * R2D, mu > 0.5 ? 43.2 : 137.9, mu > 0.5 ? 6 : 25, "deg");
    }

    {   // 3 forward, 2 left, 1 back at 2400 rpm (heading 0: forward = +x, left = +y)
        BoxSim s = make(2400, 150, 0.9);
        V3 c0 = s.centreW();
        for(int i = 0; i < 3; i++) move(s, 1, 0, 0);
        for(int i = 0; i < 2; i++) move(s, 0, -1, 0);
        move(s, -1, 0, 0);
        V3 d = s.centreW() - c0;
        check("6 tumbles: tumbles done", s.tumbles, 6, 0, "");
        check("6 tumbles: x", d.x, 1.033, 0.04, "m");
        check("6 tumbles: y", d.y, 1.031, 0.04, "m");
        if(verbose) printf("  (peak normal force in the last landing: %.0f N, brake heat %.0f J)\n", s.peakForce, s.brakeHeat);
    }

    {   // balance on the (-,-,-) corner with three pushes (N for 0.1 s)
        BoxSim s;
        s.startPose = POSE_CORNER; s.reset();
        struct { double t; V3 f; } pushes[] = {{3.0, V3(30, 0, 0)}, {6.5, V3(0, -40, 0)}, {10.0, V3(-30, 30, 0)}};
        double mx = 0;
        bool fell = false;
        while(s.t < 13.5) {
            s.push = V3();
            for(auto& p: pushes) if(s.t >= p.t && s.t < p.t + 0.1) s.push = p.f;
            s.advance(0.001);
            if(s.t > 0.5) mx = std::max(mx, s.tiltDeg);
            if(s.phase != BALANCE) { fell = true; break; }
        }
        check("corner balance: still balancing at 13.5 s", fell ? 0 : 1, 1, 0, "");
        check("corner balance: max tilt after 0.5 s", mx, 3.61, 1.5, "deg");
        if(verbose) printf("  (wheels at the end: %.0f / %.0f / %.0f rpm)\n", s.rpm(0), s.rpm(1), s.rpm(2));
    }

    // waddle: 3 cycles, without alternating sides. Not against the MuJoCo numbers (x +21.4, y -4.2 cm, yaw +1.1):
    // the study's controller holds the yaw wheel with hold() until its brake time, which brakes it at full torque
    // at once, then keeps driving it backwards until the brake takes over -- that isn't the intended gait. Here:
    // it walks forward without drifting or turning.
    {
        BoxSim s = make(2400, 150, 0.9);
        s.fw.waddleAlternate = false;
        V3 c0 = s.centreW();
        double t0 = s.t;
        s.input.waddle = true;
        while(s.waddleCycles < 2 && s.t - t0 < 60) s.advance(0.001);
        s.input.waddle = false;   // the third cycle ends the waddle
        while(s.phase != IDLE && s.t - t0 < 60) s.advance(0.001);
        V3 d = s.centreW() - c0;
        checkRange("waddle 3 cycles: x (MuJoCo +21.4)", d.x * 100, 10, 25, "cm");
        checkRange("waddle 3 cycles: y (MuJoCo -4.2)", d.y * 100, -3, 3, "cm");
        checkRange("waddle 3 cycles: yaw (MuJoCo +1.1)", s.heading * R2D, -4, 4, "deg");
        if(verbose) printf("  (waddle took %.1f s, MuJoCo 17.3 s)\n", s.t - t0);
    }

    // beyond the study: the tumble wheel spun up again during the tumble, stick held forward -- straight, and faster
    // than without (43.2 s for 6 tumbles)
    {
        BoxSim s = make(2400, 150, 0.9);
        s.fw.respin = true;
        V3 c0 = s.centreW();
        double t0 = s.t;
        s.input.fwd = 1;
        while(s.tumbles < 6 && s.t - t0 < 60) s.advance(0.001);
        s.input.fwd = 0;
        while(s.phase != IDLE && s.t - t0 < 70) s.advance(0.001);
        V3 d = s.centreW() - c0;
        checkRange("respin, 6 tumbles held: x", d.x, 3.05, 3.15, "m");
        checkRange("respin, 6 tumbles held: y", d.y, -0.03, 0.03, "m");
        checkRange("respin, 6 tumbles held: time", s.t - t0, 30, 36, "s");
    }

    printf(failures ? "boxsim check FAILED (%d outside tolerance)\n" : "boxsim check: within tolerance of the MuJoCo study\n", failures);
    return failures ? 1 : 0;
}
