// The D-O plugin (BBSimPlugin.h): DOSim with the inputs, default mixes and parameters of the D-O firmware
// (NewDODroid), and its telemetry channels in the convention of the D-O model (apps/models/DO/model.urdf) and
// ROS REP-103: x forward, y left, z up, angles counter-clockwise about the axis, radians, metres.
#include "DOSim.h"
#include "DOAutotune.h"   // BBDroids DODroid: the firmware's autotune, plain C++
#include "PluginSupport.h"

#include <algorithm>
#include <cstdio>
#include <deque>
#include <memory>
#include <cstring>
#include <string>

using namespace simcore;
using dosim::DOSim;
using dosim::Params;
using dosim::D2R;
using dosim::R2D;

namespace {

// Firmware parameters the simulation doesn't model: kept only so the parameter list matches the droid
enum NotSim { NECK_OFFSET, HEAD_ROLL_OFFSET, HEAD_PITCH_OFFSET, HEADING_OFFSET, AERIAL_OFFSET, AERIAL_ANIM,
              FA_AERIAL_SPEED, FA_ANNEAL_TIME, NUM_NOTSIM };

// The head assembly and the neck's counterweight, as a builder can weigh and measure them. The simulation only
// needs their sum (dosim::Params mHead, headMoment, headInertia: total mass, net m*d about the axle, inertia about
// the axle); the plugin computes it from these. Defaults: the simulation's (balanced, 1.2 kg, 0.022 kg m^2) --
// placeholders until measured. A droid without counterweight: cwMass 0.
struct Head {
    double mass = 0.8;       // kg, head, headbox and neck without the counterweight
    double moment = 0.04;    // kg m, their m*d above the axle (the head pulls the chassis when the neck tilts)
    double inertia = 0.018;  // kg m^2, about the axle
    double cwMass = 0.4;     // kg, counterweight on the neck, opposite the head
    double cwDist = 0.1;     // m, its centre of mass below the axle
};

// The firmware's autotune (DODroid DOAutotune), run against the simulation: it gets the sensor values at 50 Hz and
// drives the droid (PWM or speed goal) as it would on the droid; its trial and final values go into the
// firmware parameters. AT_ALL runs station, wheel loop and balance one after the other.
enum AutotuneRun { AT_OFF, AT_STATION, AT_WHEELS, AT_BALANCE, AT_ALL };
static const double TICKS_PER_MM = 979.2 * (97.0 / 18.0) / 722.566;   // the firmware's encoder gain
static const double WHEEL_RADIUS = 722.566 / (2 * M_PI);              // mm, the firmware's

struct Autotune {
    std::unique_ptr<DOAutotune> at;
    int run = AT_OFF;                 // what was asked for (AT_OFF: nothing running)
    std::deque<DOAutotune::Phase> todo;
    DOAutotune::Phase phase = DOAutotune::IDLE;
    double nextStep = 0, settleUntil = 0, t0 = 0;
    std::string status = "not run", last, result;
    int savedMode = -1;               // the drive mode setting before the autotune (it runs in velocity mode)
    DOAutotune::Command cmd{DOAutotune::Command::DRIVE, 0, 0, 0};
};
static Autotune* g_logTo = nullptr;   // the instance whose autotune is stepping (logging has no context pointer)
static double g_logT = 0;

struct Instance {
    DOSim sim;
    Head head;
    Autotune tune;
    double notSim[NUM_NOTSIM] = {0, 0, 0, 0, 0, -45, 0.05, 0.5};
    CallbackTerrain terrain;
    bool driveOn = true;
};

static const char* phaseName(DOAutotune::Phase ph) {
    switch(ph) {
    case DOAutotune::STATION: return "station"; case DOAutotune::GROUND_WHEELS: return "wheel loop";
    case DOAutotune::BALANCE: return "balance"; case DOAutotune::DONE: return "done"; case DOAutotune::ABORTED: return "aborted";
    default: return "idle";
    }
}
static void autotuneLog(const char* line) {
    if(!g_logTo) return;
    char b[300]; snprintf(b, sizeof b, "[%6.1f s] %s", g_logT, line);
    printf("Autotune %s\n", b);
    fflush(stdout);
    g_logTo->last = line;
}
static DOAutotune::Params tunedParams(const Params& p) {
    return {float(p.wheelKp), float(p.wheelKi), float(p.balKp), float(p.balKd), float(p.ffAccel), float(p.ffSpeed), float(p.accel), float(p.jerk)};
}
static void applyTuned(DOSim& sim, const DOAutotune::Params& a) {
    sim.p.wheelKp = a.wheelKp; sim.p.wheelKi = a.wheelKi; sim.p.balKp = a.balKp; sim.p.balKd = a.balKd;
    sim.p.ffAccel = a.ffAccel; sim.p.ffSpeed = a.ffSpeed; sim.p.accel = a.accel; sim.p.jerk = a.jerk;
    sim.applyParams();
}
static void autotuneRelease(Instance& in) {   // back to the remote / keyboard
    in.sim.pwmOverride = false; in.sim.p.station = false; in.sim.input.vel = 0; in.sim.input.rot = 0;
    if(in.tune.savedMode >= 0) { in.sim.p.driveMode = dosim::ModeSetting(in.tune.savedMode); in.tune.savedMode = -1; }
    in.sim.input.driveOn = in.driveOn;
}
static void autotuneStop(Instance& in, const char* why) {
    Autotune& t = in.tune;
    if(t.run == AT_OFF) return;
    if(t.at && (t.phase == DOAutotune::STATION || t.phase == DOAutotune::GROUND_WHEELS || t.phase == DOAutotune::BALANCE)) t.status = why;
    t.run = AT_OFF; t.todo.clear(); t.at.reset(); t.phase = DOAutotune::IDLE;
    autotuneRelease(in);
}
// next phase from the list: 2 s to settle first (into or out of the station)
static void autotuneNext(Instance& in) {
    Autotune& t = in.tune;
    if(t.todo.empty()) { t.run = AT_OFF; t.at.reset(); autotuneRelease(in); return; }
    DOAutotune::Phase ph = t.todo.front(); t.todo.pop_front();
    in.sim.pwmOverride = false; in.sim.input.vel = in.sim.input.rot = 0;
    // out of the station onto the ground: as the builder would set it down -- standing, wheels still, back at the start
    // (the parameters stay; the relay test leaves the wheels spinning)
    if(in.sim.p.station && ph != DOAutotune::STATION) { in.sim.p.station = false; double tNow = in.sim.t; in.sim.reset(); in.sim.t = tNow; }
    in.sim.p.station = ph == DOAutotune::STATION;
    in.sim.input.driveOn = true;
    t.phase = ph; t.settleUntil = in.sim.t + 2.0; t.nextStep = t.settleUntil;
    t.at.reset(new DOAutotune(float(TICKS_PER_MM), float(WHEEL_RADIUS), autotuneLog));
    t.status = std::string(phaseName(ph)) + ": settling";
}
static void autotuneStart(Instance& in, int run) {
    autotuneStop(in, "stopped");
    if(run <= AT_OFF || run > AT_ALL) return;
    Autotune& t = in.tune;
    t.run = run; t.t0 = in.sim.t; t.last.clear(); t.result.clear();
    // velocity mode: the autotune commands speeds; auto position would move the droid between its trials
    t.savedMode = in.sim.p.driveMode; in.sim.p.driveMode = dosim::SET_VEL;
    if(run == AT_STATION || run == AT_ALL) t.todo.push_back(DOAutotune::STATION);
    if(run == AT_WHEELS || run == AT_ALL) t.todo.push_back(DOAutotune::GROUND_WHEELS);
    if(run == AT_BALANCE || run == AT_ALL) t.todo.push_back(DOAutotune::BALANCE);
    printf("Autotune started (%s)\n", run == AT_ALL ? "all three phases" : phaseName(t.todo.front()));
    autotuneNext(in);
}
// one 50 Hz step of the autotune
static void autotuneStep(Instance& in) {
    Autotune& t = in.tune;
    DOSim& d = in.sim;
    if(!t.at) return;
    if(t.at->phase() == DOAutotune::IDLE) {   // settled: start the phase with the present values
        t.at->start(t.phase, tunedParams(d.p));
        t.status = std::string(phaseName(t.phase)) + ": running";
    }
    g_logTo = &t; g_logT = d.t - t.t0;
    DOAutotune::Sensors s{float(d.t), float(d.encSpeedL()), float(d.encSpeedR()), float(d.encPosL()), float(d.encPosR()),
                          float(d.pitchDeg()), float(d.pitchRateDeg()), float(d.pwmL), float(d.pwmR), float(d.curVel), float(d.curAcc)};
    t.cmd = t.at->step(s);
    g_logTo = nullptr;
    if(t.at->paramsChanged()) applyTuned(d, t.at->params());
    if(t.cmd.kind == DOAutotune::Command::PWM) { d.pwmOverride = true; d.pwmOverL = t.cmd.pwmL; d.pwmOverR = t.cmd.pwmR; }
    else { d.pwmOverride = false; d.input.vel = t.cmd.vel / (d.p.maxSpeed * d.p.speedAxisGain); d.input.rot = 0; }
    DOAutotune::Phase ph = t.at->phase();
    if(ph == DOAutotune::DONE || ph == DOAutotune::ABORTED) {
        const DOAutotune::Params& r = t.at->params();
        char b[200];
        snprintf(b, sizeof b, "wheel kp %.3f ki %.2f | bal kp %.1f kd %.1f | ff %.1f / %.1f | accel %.0f jerk %.0f",
                 r.wheelKp, r.wheelKi, r.balKp, r.balKd, r.ffAccel, r.ffSpeed, r.accel, r.jerk);
        t.result = b;
        t.status = std::string(phaseName(t.phase)) + (ph == DOAutotune::DONE ? ": done" : ": aborted");
        printf("Autotune %s after %.1f s: %s\n", t.status.c_str(), d.t - t.t0, b);
        fflush(stdout);
        if(ph == DOAutotune::ABORTED) t.todo.clear();
        autotuneNext(in);
    }
}

// ---- inputs: those of NewDODroid (DODroid.cpp), same order, default axis layout (BBRTypes.h); the secondary
// (right) remote's axes are + 19. As SimBridge (apps/SimBridge/src/SimBridgeCore.h).
#define I_CEN {-100, -50, 0, 50, 100}
#define I_POS {0, 25, 50, 75, 100}
const BBSimInput INPUTS[] = {
    // keyboard (and on-screen sticks): W / S drive, A / D turn; up / down arrows head nose down / up, left / right head
    // roll left / right side down, Q / E head heading left / right (model: head pitch + = nose up, heading + = left,
    // roll + = right side down); Z / X neck lean. Without a remote, full deflection = the servo range.
    {"turn", 0, I_CEN, 1, BBSIM_KEY_AD, 3},
    {"vel", 1, I_CEN, 1, BBSIM_KEY_WS, 3},
    {"headP", 2, I_CEN, 0, BBSIM_KEY_UPDOWN | BBSIM_KEY_INVERT, 1},
    {"headR", 3, I_CEN, 0, BBSIM_KEY_LEFTRIGHT, 1},
    {"headH", 4, I_CEN, 0, BBSIM_KEY_QE | BBSIM_KEY_INVERT, 1},
    {"nod", 1 + 19, I_CEN, 0, BBSIM_KEY_ZX, 2},
    {"vol", 8, I_POS, 0, 0, 0},
    {"drvVel", 15, I_POS, 0, 0, 0},
    {"drvPos", 15 + 19, I_POS, 0, 0, 0},
    {"headAnneal", 13, I_POS, 0, 0, 0},
    {"playGreet", 11, I_POS, 0, 0, 0},
    {"playHappy", 12, I_POS, 0, 0, 0},
    {"playSad", 14, I_POS, 0, 0, 0},
    {"twitch1", 16 + 19, I_POS, 0, 0, 0},
    {"twitch2", 127, I_POS, 0, 0, 0},
    {"twitch3", 127, I_POS, 0, 0, 0},
};
enum { IN_TURN, IN_VEL, IN_HEADP, IN_HEADR, IN_HEADH, IN_NOD, NUM_INPUTS = sizeof(INPUTS) / sizeof(INPUTS[0]) };

// ---- parameters
using Def = ParamDef<Instance>;

Def fw(const char* group, const char* name, double Params::* f, double lo, double hi, double step, const char* help) {
    return {{group, name, nullptr, "", help, BBSIM_FIRMWARE, BBSIM_FLOAT, lo, hi, step, Params().*f, nullptr, 1},
            [f](const Instance& s) { return s.sim.p.*f; },
            [f](Instance& s, double v) { s.sim.p.*f = v; s.sim.applyParams(); }};
}
Def notSim(const char* group, const char* name, NotSim i, double lo, double hi, double step, const char* help) {
    return {{group, name, nullptr, "", help, BBSIM_FIRMWARE, BBSIM_FLOAT, lo, hi, step, Instance().notSim[i], nullptr, 0},
            [i](const Instance& s) { return s.notSim[i]; },
            [i](Instance& s, double v) { s.notSim[i] = v; }};
}
static void applyHead(Instance& s);

Def phys(const char* section, const char* key, const char* label, double Params::* f, double lo, double hi, double step, const char* unit) {
    return {{section, key, label, unit, "", BBSIM_PHYSICS, step >= 2 ? BBSIM_SIGN : BBSIM_FLOAT, lo, hi, step, Params().*f, nullptr, 1},
            [f](const Instance& s) { return s.sim.p.*f; },
            [f](Instance& s, double v) { s.sim.p.*f = v; s.sim.applyParams(); }};
}
Def physBool(const char* section, const char* key, const char* label, bool Params::* f) {
    return {{section, key, label, "", "", BBSIM_PHYSICS, BBSIM_BOOL, 0, 1, 1, Params().*f ? 1.0 : 0.0, nullptr, 1},
            [f](const Instance& s) { return s.sim.p.*f ? 1.0 : 0.0; },
            [f](Instance& s, double v) { s.sim.p.*f = v != 0; }};
}

std::vector<Def> makeParams() {
    using P = Params;
    std::vector<Def> d = {
        fw("drive", "max_speed", &P::maxSpeed, 100, 2000, 10, "Maximum speed in mm/s (only honored in speed control mode)"),
        fw("drive", "accel", &P::accel, 100, 8000, 50, "Acceleration in mm/s^2 (setpoint ramp)"),
        fw("drive", "jerk", &P::jerk, 0, 100000, 500, "Jerk limit of the speed ramp (S-curve) in mm/s^3, 0 = off (firmware: Drive.jerk)"),
        fw("drive", "speed_axis_gain", &P::speedAxisGain, 0, 2, 0.05, "Gain for controller speed axis"),
        fw("drive", "rot_axis_gain", &P::rotAxisGain, 0, 2, 0.05, "Gain for controller rot axis"),
        fw("drive", "mot_deadband", &P::motorDeadband, 0, 40, 1, "Deadband for drive motors (PWM)"),
        fw("drive", "lean_head_to_body", &P::leanHeadToBody, -1, 1, 0.05, "Lean multiplier to counter head motion with body motion"),
    };
    d.push_back({{"drive", "auto_pos_control", nullptr, "", "Automatically switch to position control when the stick is idle",
                  BBSIM_FIRMWARE, BBSIM_BOOL, 0, 1, 1, 1, nullptr, 1},
                 [](const Instance& s) { return s.sim.p.driveMode == dosim::SET_AUTOPOS ? 1.0 : 0.0; },
                 [](Instance& s, double v) {
                     if(v != 0) s.sim.p.driveMode = dosim::SET_AUTOPOS;
                     else if(s.sim.p.driveMode == dosim::SET_AUTOPOS) s.sim.p.driveMode = dosim::SET_VEL;
                 }});
    d.push_back({{"drive", "auto_pos_at_rest", nullptr, "", "Auto position only at rest, switch without resetting balance and wheel controllers (firmware: Position.auto_at_rest)",
                  BBSIM_FIRMWARE, BBSIM_BOOL, 0, 1, 1, 0, nullptr, 1},
                 [](const Instance& s) { return s.sim.p.autoPosAtRest ? 1.0 : 0.0; },
                 [](Instance& s, double v) { s.sim.p.autoPosAtRest = v != 0; }});
    d.push_back({{"head", "head_look", "Look-goal head solve", "", "Experiment, not in the firmware: the head stick and free animation "
                  "say where the head looks (heading, then a nod about the head's own sideways axis, then a roll), solved into "
                  "D-O's pitch / heading / roll servos. Nod and roll shrink where the servo ranges run out (near 90 deg heading)",
                  BBSIM_FIRMWARE, BBSIM_BOOL, 0, 1, 1, 0, nullptr, 1},
                 [](const Instance& s) { return s.sim.p.headLook ? 1.0 : 0.0; },
                 [](Instance& s, double v) { s.sim.p.headLook = v != 0; }});
    d.push_back({{"head", "head_look_fade", "Look solve: fade from heading", "deg", "Experiment: from this heading on, the look nod and "
                  "roll fade out towards 90 deg, where D-O's chain can't nod the head",
                  BBSIM_FIRMWARE, BBSIM_FLOAT, 30, 89, 1, 70, nullptr, 1},
                 [](const Instance& s) { return s.sim.p.headLookFade; },
                 [](Instance& s, double v) { s.sim.p.headLookFade = v; }});
    for(Def x: {
        fw("pid", "wheel_kp", &P::wheelKp, 0, 0.5, 0.005, "Proportional constant for wheel speed PID controller"),
        fw("pid", "wheel_ki", &P::wheelKi, 0, 3, 0.01, "Integrative constant for wheel speed PID controller"),
        fw("pid", "wheel_kd", &P::wheelKd, 0, 0.1, 0.001, "Derivative constant for wheel speed PID controller"),
        fw("pid", "bal_kp", &P::balKp, 0, 60, 0.5, "Proportional constant for balance PID controller"),
        fw("pid", "bal_ki", &P::balKi, 0, 30, 0.5, "Integrative constant for balance PID controller"),
        fw("pid", "bal_kd", &P::balKd, 0, 5, 0.05, "Derivative constant for balance PID controller"),
        fw("pid", "bal_ff_accel", &P::ffAccel, -60, 60, 0.5, "Balance goal shift per ramp acceleration (expected lean), deg per m/s^2 (firmware: Balance.ff_accel)"),
        fw("pid", "bal_ff_speed", &P::ffSpeed, -60, 60, 0.5, "Balance goal shift per ramp speed (expected lean), deg per m/s (firmware: Balance.ff_speed)"),
        fw("pid", "auto_pos_kp", &P::autoPosKp, 0, 20, 0.1, "Proportional constant for auto position PID controller"),
        fw("pid", "auto_pos_ki", &P::autoPosKi, 0, 5, 0.05, "Integrative constant for auto position PID controller"),
        fw("pid", "auto_pos_kd", &P::autoPosKd, 0, 2, 0.01, "Derivative constant for auto position PID controller"),
        fw("pid", "pos_kp", &P::posKp, 0, 10, 0.05, "Proportional constant for position PID controller (DRIVE_POS)"),
        fw("pid", "pos_ki", &P::posKi, 0, 5, 0.05, "Integrative constant for position PID controller (DRIVE_POS)"),
        fw("pid", "pos_kd", &P::posKd, 0, 2, 0.01, "Derivative constant for position PID controller (DRIVE_POS)"),

        fw("head", "neck_range", &P::neckRange, 5, 90, 1, "Neck servo movement range (degrees)"),
        notSim("head", "neck_offset", NECK_OFFSET, -45, 45, 0.5, "Neck servo offset"),
        fw("head", "head_roll_range", &P::headRollRange, 0, 180, 1, "Head roll servo movement range"),
        notSim("head", "head_roll_offset", HEAD_ROLL_OFFSET, -45, 45, 0.5, "Head roll servo offset"),
        fw("head", "head_pitch_range", &P::headPitchRange, 0, 180, 1, "Head pitch servo movement range"),
        notSim("head", "head_pitch_offset", HEAD_PITCH_OFFSET, -45, 45, 0.5, "Head pitch servo offset"),
        fw("head", "heading_range", &P::headHeadingRange, 0, 180, 1, "Head heading servo movement range (firmware: head_heading_range)"),
        notSim("head", "heading_offset", HEADING_OFFSET, -45, 45, 0.5, "Head heading servo offset (firmware: head_heading_offset)"),
        notSim("head", "aerial_offset", AERIAL_OFFSET, -90, 90, 1, "Offset for aerials"),
        notSim("head", "aerial_anim", AERIAL_ANIM, -90, 90, 1, "Animation angle for aerials"),

        fw("fa", "fa_neck_imu_pitch", &P::faNeckIMUPitch, -4, 4, 0.05, "Free Anim - neck on IMU pitch"),
        fw("fa", "fa_neck_imu_accel", &P::faNeckIMUAccel, -0.1, 0.1, 0.001, "Free Anim - neck on IMU accel (not simulated: no acceleration in the model)"),
        fw("fa", "fa_neck_sp_accel", &P::faNeckSPAccel, -0.1, 0.1, 0.001, "Free Anim - neck on accel setpoint"),
        fw("fa", "fa_neck_speed", &P::faNeckSpeed, -0.2, 0.2, 0.001, "Free Anim - neck on wheel speed"),
        fw("fa", "fa_neck_speed_sp", &P::faNeckSpeedSP, -0.2, 0.2, 0.001, "Free Anim - neck on wheel speed setpoint"),
        fw("fa", "fa_head_pitch_sp", &P::faHeadPitchSpeedSP, -0.1, 0.1, 0.001, "Free Anim - head pitch on wheel speed setpoint (firmware: fa_head_pitch_speed_sp)"),
        fw("fa", "fa_head_roll_turn", &P::faHeadRollTurn, -1, 1, 0.01, "Free Anim - head roll on turn speed"),
        fw("fa", "fa_heading_turn", &P::faHeadHeadingTurn, -1, 1, 0.01, "Free Anim - head heading on turn speed (firmware: fa_head_heading_turn)"),
        notSim("fa", "fa_aerial_speed", FA_AERIAL_SPEED, -1, 1, 0.01, "Free Anim - aerial position on wheel speed setpoint"),
        notSim("fa", "fa_anneal_time", FA_ANNEAL_TIME, 0, 10, 0.05, "Free Anim - head anneal time (firmware: fa_head_anneal_time)"),
    }) d.push_back(x);
    // fa_neck_imu_accel exists in the model's parameters but has no effect there
    for(auto& x: d) if(!strcmp(x.info.name, "fa_neck_imu_accel")) x.info.simulated = 0;

    // ---- simulator controls
    d.push_back({{"Drive", "drive_mode", "Mode", "", "Velocity, position (stick = position offset), or velocity with auto position after 500 ms idle (firmware default)",
                  BBSIM_CONTROL, BBSIM_CHOICE, 0, 2, 1, dosim::SET_AUTOPOS, "Velocity|Position|Auto position", 1},
                 [](const Instance& s) { return double(s.sim.p.driveMode); },
                 [](Instance& s, double v) { int m = int(v); if(m >= 0 && m <= 2) s.sim.p.driveMode = dosim::ModeSetting(m); }});
    d.push_back({{"Drive", "autotune", "Autotune", "", "The firmware's autotune (DODroid DOAutotune) against this simulation: station (body held, "
                  "wheels free), wheel loop and balance on the ground, or all three. It drives the droid itself; the values it finds go "
                  "into the droid parameters. The panel shows its progress, the console its log. Reset starts it again, Off or drive off stops it",
                  BBSIM_CONTROL, BBSIM_CHOICE, 0, 4, 1, AT_OFF, "Off|Station (wheels free)|Ground: wheel loop|Ground: balance|All three", 1},
                 [](const Instance& s) { return double(s.tune.run); },
                 [](Instance& s, double v) { int r = int(v); if(r == AT_OFF) autotuneStop(s, "stopped"); else if(r != s.tune.run) autotuneStart(s, r); }});

    // ---- physics (private to the simulator)
    std::string grounds;
    for(int i = 0; i < dosim::NUM_GROUNDS; i++) grounds += std::string(i ? "|" : "") + dosim::GROUNDS[i].label;
    static std::string groundChoices = grounds;
    d.push_back({{"Ground", "ground", "Ground", "", "Floor presets: rolling resistance, constant and viscous part",
                  BBSIM_PHYSICS, BBSIM_CHOICE, -1, dosim::NUM_GROUNDS - 1, 1, 0, groundChoices.c_str(), 1},
                 [](const Instance& s) {
                     for(int i = 0; i < dosim::NUM_GROUNDS; i++)
                         if(fabs(s.sim.p.crr - dosim::GROUNDS[i].crr) < 1e-9 && fabs(s.sim.p.cRoll - dosim::GROUNDS[i].cRoll) < 1e-9) return double(i);
                     return -1.0;
                 },
                 [](Instance& s, double v) {
                     int i = int(v);
                     if(i >= 0 && i < dosim::NUM_GROUNDS) { s.sim.p.crr = dosim::GROUNDS[i].crr; s.sim.p.cRoll = dosim::GROUNDS[i].cRoll; }
                 }});
    // head and counterweight (see Head)
    auto head = [&](const char* key, const char* label, double Head::* f, double lo, double hi, double step, const char* unit, const char* help) {
        d.push_back({{"Head and counterweight", key, label, unit, help, BBSIM_PHYSICS, BBSIM_FLOAT, lo, hi, step, Head().*f, nullptr, 1},
                     [f](const Instance& s) { return s.head.*f; },
                     [f](Instance& s, double v) { s.head.*f = v; applyHead(s); }});
    };
    head("headMass", "Head assembly mass", &Head::mass, 0, 3, 0.05, "kg", "Head, headbox and neck, without the counterweight");
    head("headMd", "Head moment above axle (m*d)", &Head::moment, 0, 0.5, 0.005, "kg m",
         "Head assembly mass times its centre of mass's distance above the axle, neck upright");
    head("headI", "Head inertia about axle", &Head::inertia, 0.002, 0.3, 0.002, "kg m2", "Head assembly, about the axle");
    head("cwMass", "Counterweight mass (0 = none)", &Head::cwMass, 0, 3, 0.05, "kg",
         "The neck's counterweight, opposite the head. 0 for droids without one");
    head("cwDist", "Counterweight below axle", &Head::cwDist, 0, 0.12, 0.002, "m", "Its centre of mass's distance below the axle");
    for(Def x: {
        phys("Ground", "crr", "Rolling resistance, constant (x weight)", &P::crr, 0, 0.15, 0.005, ""),
        phys("Ground", "cRoll", "Rolling resistance, viscous", &P::cRoll, 0, 15, 0.1, "N/(m/s)"),
        phys("Masses", "mc", "Chassis mass incl. lead", &P::mc, 1, 8, 0.05, "kg"),
        phys("Masses", "lc", "Chassis CoM below axle", &P::lc, 0, 0.12, 0.001, "m"),
        phys("Masses", "mw", "Wheel halves mass", &P::mw, 0.1, 2, 0.05, "kg"),
        phys("Mechanics", "r", "Wheel radius", &P::r, 0.09, 0.15, 0.001, "m"),
        phys("Mechanics", "b", "Track width", &P::b, 0.05, 0.2, 0.001, "m"),
        phys("Mechanics", "wheelK", "Wheel inertia factor (1 = ring)", &P::wheelK, 0.3, 1, 0.05, ""),
        phys("Mechanics", "Ic", "Chassis inertia about its CoM", &P::Ic, 0.001, 0.05, 0.001, "kg m2"),
        phys("Mechanics", "Iz", "Yaw inertia", &P::Iz, 0.005, 0.1, 0.001, "kg m2"),
        phys("Mechanics", "cYaw", "Yaw scrub friction", &P::cYaw, 0, 0.5, 0.005, "Nm/(rad/s)"),
        phys("Mechanics", "bBear", "Bearing friction per side", &P::bBear, 0, 0.1, 0.001, "Nm/(rad/s)"),
        physBool("Mechanics", "turning", "Yaw dynamics", &P::turning),
        phys("Motors and servo", "tauStall", "Motor stall torque per side at wheel", &P::tauStall, 0.5, 6, 0.1, "Nm"),
        phys("Motors and servo", "vNoLoad", "Motor no-load speed at PWM 255", &P::vNoLoad, 500, 3000, 50, "mm/s"),
        phys("Motors and servo", "servoStall", "Neck servo stall torque", &P::servoStall, 0.3, 5, 0.1, "Nm"),
        phys("Motors and servo", "servoNoLoad", "Neck servo no-load speed", &P::servoNoLoad, 10, 120, 1, "rpm"),
        phys("Motors and servo", "neckGear", "Neck gear (servo deg per neck deg)", &P::neckGear, 1, 3, 0.01, ""),
        phys("Motors and servo", "servoF", "Servo position loop bandwidth", &P::servoF, 0.5, 15, 0.1, "Hz"),
        phys("Motors and servo", "servoZeta", "Servo position loop damping", &P::servoZeta, 0.1, 2, 0.05, ""),
        phys("Motors and servo", "headServoSpeed", "Head servo speed (0 = no servo model)", &P::headServoSpeed, 0, 1000, 10, "deg/s"),
        phys("Motors and servo", "headServoF", "Head servo bandwidth", &P::headServoF, 0.5, 20, 0.5, "Hz"),
        phys("Motors and servo", "motorStiction", "Motor and gear static friction per side (0 = none)", &P::motorStiction, 0, 1, 0.01, "Nm"),
        phys("Sensors", "imuPitchSign", "IMU pitch sign (+1 = nose down positive)", &P::imuPitchSign, -1, 1, 2, ""),
        phys("Sensors", "neckServoSign", "Neck servo sign (+1 = positive is backward)", &P::neckServoSign, -1, 1, 2, ""),
        phys("Sensors", "pitchAtRest", "Pitch at rest (calibration)", &P::pitchAtRest, -10, 10, 0.1, "deg"),
        physBool("Sensors", "encoderQuantize", "Encoder quantisation", &P::encoderQuantize),
        phys("Firmware constants", "wheelIBound", "Wheel PID I bound (firmware 255)", &P::wheelIBound, 0, 2000, 5, "mm"),
        phys("Firmware constants", "balErrDeadband", "Balance error deadband (firmware 1)", &P::balErrDeadband, 0, 3, 0.1, "deg"),
        phys("Firmware constants", "posStickRange", "DRIVE_POS offset at full stick (firmware 1000)", &P::posStickRange, 100, 3000, 50, "mm"),
    }) d.push_back(x);
    return d;
}

const std::vector<Def>& params() { static std::vector<Def> p = makeParams(); return p; }
const std::vector<BBSimParam>& paramInfo() { static std::vector<BBSimParam> p = paramInfos(params()); return p; }

// ---- telemetry channels (units: BBRTelemetry.h)
enum { U_NONE = 0, U_RAD, U_RAD_S, U_DEG, U_DEG_S, U_M, U_M_S, U_M_S2, U_MM, U_MM_S, U_A, U_V, U_W, U_NM, U_PERCENT, U_PWM };
struct Channel { BBSimChannel info; double (*get)(const DOSim&); };
const Channel CHANNELS[] = {
    // Base: where the droid is and where it heads (odometry over ground, from the start)
    {{"base", "x", U_M, 0.01f}, [](const DOSim& s) { return s.wX; }},
    {{"base", "y", U_M, 0.01f}, [](const DOSim& s) { return -s.wZ; }},
    {{"base", "yaw", U_RAD, 0.001f}, [](const DOSim& s) { return wrapPi(-s.psi); }},
    {{"base", "speed", U_M_S, 0.001f}, [](const DOSim& s) { return s.qd[0]; }},
    {{"base", "yaw_rate", U_RAD_S, 0.001f}, [](const DOSim& s) { return -s.psiDot; }},
    {{"base", "roll", U_RAD, 0.001f}, [](const DOSim&) { return 0.0; }},
    // Body: chassis (= IMU) pitch, + = nose down; neck relative to the chassis, + = forward
    {{"body", "pitch", U_RAD, 0.001f}, [](const DOSim& s) { return s.pitchDeg() * D2R; }},
    {{"body", "pitch_rate", U_RAD_S, 0.001f}, [](const DOSim& s) { return -s.qd[1]; }},
    {{"body", "neck_rel", U_RAD, 0.001f}, [](const DOSim& s) { return s.neckRel(); }},
    {{"body", "neck_servo", U_DEG, 0.01f}, [](const DOSim& s) { return s.neckGoal; }},
    // Drive: wheels relative to the chassis (encoders), motor commands, speed setpoints
    {{"drive", "wheelL_ang", U_RAD, 0.001f}, [](const DOSim& s) { return wrapPi(s.wheelAngleL()); }},
    {{"drive", "wheelR_ang", U_RAD, 0.001f}, [](const DOSim& s) { return wrapPi(s.wheelAngleR()); }},
    {{"drive", "wheelL_vel", U_RAD_S, 0.001f}, [](const DOSim& s) { return s.wheelRateL(); }},
    {{"drive", "wheelR_vel", U_RAD_S, 0.001f}, [](const DOSim& s) { return s.wheelRateR(); }},
    {{"drive", "pwmL", U_PWM, 1.0f}, [](const DOSim& s) { return s.pwmL; }},
    {{"drive", "pwmR", U_PWM, 1.0f}, [](const DOSim& s) { return s.pwmR; }},
    {{"drive", "vel_setpoint", U_M_S, 0.001f}, [](const DOSim& s) { return s.goalVel / 1000; }},
    {{"drive", "vel_ramped", U_M_S, 0.001f}, [](const DOSim& s) { return s.curVel / 1000; }},
    // Head: the servos (actual), + = counter-clockwise about the axis (pitch + = nose down). A positive servo
    // angle (firmware degrees) pitches the head nose up, but turns and rolls it counter-clockwise -- checked on
    // the real droid (2026-12-01).
    {{"head", "pitch", U_RAD, 0.001f}, [](const DOSim& s) { return -s.headPitchAct * D2R; }},
    {{"head", "heading", U_RAD, 0.001f}, [](const DOSim& s) { return s.headHeadingAct * D2R; }},
    {{"head", "roll", U_RAD, 0.001f}, [](const DOSim& s) { return s.headRollAct * D2R; }},
    {{"head", "pitch_goal", U_RAD, 0.001f}, [](const DOSim& s) { return -s.headPitch * D2R; }},
    {{"head", "heading_goal", U_RAD, 0.001f}, [](const DOSim& s) { return s.headHeading * D2R; }},
    {{"head", "roll_goal", U_RAD, 0.001f}, [](const DOSim& s) { return s.headRoll * D2R; }},
    // Controller internals
    {{"ctrl", "mode", U_NONE, 1.0f}, [](const DOSim& s) { return double(s.mode); }},
    {{"ctrl", "balance_out", U_MM_S, 0.1f}, [](const DOSim& s) { return s.balanceOutput(); }},
};
const int NUM_CHANNELS = sizeof(CHANNELS) / sizeof(CHANNELS[0]);
const std::vector<BBSimChannel>& channelInfo() {
    static std::vector<BBSimChannel> c;
    if(c.empty()) for(const auto& ch: CHANNELS) c.push_back(ch.info);
    return c;
}
int channelIndex(const char* group, const char* name) {
    for(int i = 0; i < NUM_CHANNELS; i++) if(!strcmp(CHANNELS[i].info.group, group) && !strcmp(CHANNELS[i].info.name, name)) return i;
    return -1;
}

// ---- the plugin functions
Instance* I(BBSimInstance* s) { return reinterpret_cast<Instance*>(s); }

BBSimInstance* create() { return reinterpret_cast<BBSimInstance*>(new Instance); }
void destroy(BBSimInstance* s) { delete I(s); }
// head and counterweight into the simulation's lumped parameters
static void applyHead(Instance& s) {
    const Head& h = s.head;
    s.sim.p.mHead = h.mass + h.cwMass;
    s.sim.p.headMoment = h.moment - h.cwMass * h.cwDist;
    s.sim.p.headInertia = h.inertia + h.cwMass * h.cwDist * h.cwDist;
    s.sim.applyParams();
}

// A running (requested) autotune starts again from the beginning; Off stops it
void reset(BBSimInstance* s) {
    Instance& in = *I(s);
    int run = in.tune.run;
    autotuneStop(in, "restarted (reset)");
    in.sim.reset();
    in.sim.input.driveOn = in.driveOn;
    if(run != AT_OFF) autotuneStart(in, run);
}
double getParam(BBSimInstance* s, int i) { return i >= 0 && i < (int)params().size() ? params()[i].get(*I(s)) : 0; }
void setParam(BBSimInstance* s, int i, double v) { if(i >= 0 && i < (int)params().size()) params()[i].set(*I(s), v); }

// As the browser simulation with a remote: head angles unscaled, +-1 = +-180 degrees (the firmware's convention)
void setInputs(BBSimInstance* s, const double* v, int remote) {
    dosim::Input& in = I(s)->sim.input;
    // a remote's head stick is unscaled; keyboard and on-screen sticks span the servo ranges
    const dosim::Params& p = I(s)->sim.p;
    double sp = remote ? 180 : p.headPitchRange, sh = remote ? 180 : p.headHeadingRange, sr = remote ? 180 : p.headRollRange;
    if(I(s)->tune.run != AT_OFF) {   // the autotune drives; the head stays with the remote
        in.headP = clamp1(v[IN_HEADP]) * sp; in.headH = clamp1(v[IN_HEADH]) * sh; in.headR = clamp1(v[IN_HEADR]) * sr;
        return;
    }
    in.vel = clamp1(v[IN_VEL]); in.rot = clamp1(v[IN_TURN]); in.lean = clamp1(v[IN_NOD]);
    in.headP = clamp1(v[IN_HEADP]) * sp; in.headH = clamp1(v[IN_HEADH]) * sh; in.headR = clamp1(v[IN_HEADR]) * sr;
}
void setDriveOn(BBSimInstance* s, int on) {
    Instance& in = *I(s);
    in.driveOn = on != 0;
    if(!on) autotuneStop(in, "stopped (drive off)");
    in.sim.input.driveOn = on != 0;
}
void setTerrain(BBSimInstance* s, BBSimGradientFn fn, void* ctx) {
    Instance& in = *I(s);
    in.terrain.fn = fn; in.terrain.ctx = ctx;
    in.sim.terrain = fn ? &in.terrain : nullptr;
}
// With the autotune running: in pieces of whole milliseconds, stepping it every 20 ms of simulated time
void advance(BBSimInstance* s, double dt) {
    Instance& in = *I(s);
    long ms = lround(dt * 1000);
    while(ms > 0) {
        Autotune& t = in.tune;
        if(t.run == AT_OFF) { in.sim.advance(ms * 0.001); return; }
        long toStep = std::max(0L, (long)lround((t.nextStep - in.sim.t) * 1000));
        if(toStep == 0) {
            if(in.sim.t >= t.settleUntil - 1e-9) autotuneStep(in);
            t.nextStep += 0.02;
            continue;
        }
        long n = std::min(ms, toStep);
        in.sim.advance(n * 0.001);
        ms -= n;
    }
}

void getState(BBSimInstance* s, BBSimState* o) {
    const DOSim& d = I(s)->sim;
    o->t = d.t; o->x = d.wX; o->z = d.wZ; o->yaw = d.psi; o->speed = d.qd[0];
    o->telSpeed = d.qd[0]; o->telPitch = d.pitchDeg(); o->telRoll = 0; o->telHeading = wrap360(d.psi * R2D);
    o->telMode = !d.input.driveOn ? 0 : d.p.driveMode == dosim::SET_VEL ? 1 : d.p.driveMode == dosim::SET_AUTOPOS ? 2 : 3;
    o->mass = d.p.mw + d.p.mc + d.p.mHead;
    o->contactRadius = 0.16;
    o->modelHeight = d.p.r;   // the D-O model's origin is the axle
}
void readChannels(BBSimInstance* s, double* out) {
    const DOSim& d = I(s)->sim;
    for(int i = 0; i < NUM_CHANNELS; i++) out[i] = CHANNELS[i].get(d);
}

int readout(BBSimInstance* s, int i, const char** label, char* b, int n) {
    const DOSim& d = I(s)->sim;
    switch(i) {
    case 0: *label = "Mode"; snprintf(b, n, "%s", dosim::modeName(d.mode)); return 1;
    case 1: *label = "Speed over ground"; snprintf(b, n, "%.0f mm/s", d.qd[0] * 1000); return 1;
    case 2: *label = "Setpoint / ramped"; snprintf(b, n, "%.0f / %.0f mm/s", d.goalVel, d.curVel); return 1;
    case 3: *label = "Pitch (IMU)"; snprintf(b, n, "%.1f deg", d.pitchDeg()); return 1;
    case 4: *label = "Neck servo"; snprintf(b, n, "%.1f deg", d.neckGoal); return 1;
    case 5: *label = "PWM left / right"; snprintf(b, n, "%.0f / %.0f", d.pwmL, d.pwmR); return 1;
    case 6: *label = "Yaw rate"; snprintf(b, n, "%.0f deg/s", d.psiDot * R2D); return 1;
    case 7: *label = "Lateral accel."; snprintf(b, n, "%.2f of %.1f m/s2", d.lateralAccel(), d.lateralLimit()); return 1;
    case 8: *label = "Inputs vel / turn"; snprintf(b, n, "%.2f / %.2f", d.input.vel, d.input.rot); return 1;
    case 9: *label = "Autotune"; snprintf(b, n, "%s", I(s)->tune.status.c_str()); return 1;
    case 10: *label = "  last"; snprintf(b, n, "%s", I(s)->tune.last.empty() ? "-" : I(s)->tune.last.c_str()); return 1;
    case 11: *label = "  result"; snprintf(b, n, "%s", I(s)->tune.result.empty() ? "-" : I(s)->tune.result.c_str()); return 1;
    case 12: *label = "Head pitch / heading / roll"; snprintf(b, n, "%.0f / %.0f / %.0f deg%s", d.headPitch, d.headHeading, d.headRoll,
                                                              d.p.headLook && d.headLookShare < 0.999 ? " (look limited)" : ""); return 1;
    }
    return 0;
}

const BBSimPlotSeries* plot() {
    static BBSimPlotSeries p[3] = {
        {"setpoint", channelIndex("drive", "vel_setpoint"), 1000},
        {"ramped", channelIndex("drive", "vel_ramped"), 1000},
        {"over ground", channelIndex("base", "speed"), 1000},
    };
    return p;
}

} // namespace

extern "C" BBSIM_EXPORT const BBSimPlugin* bbsim_plugin(void) {
    static BBSimPlugin p;
    if(p.apiVersion == 0) {
        p.apiVersion = BBSIM_API_VERSION;
        p.id = "do";
        p.title = "D-O";
        p.defaultName = "DOSim";
        p.modelName = "DO";
        p.droidType = 2;   // DROID_TYPE_BALANCING_1AXIS
        p.keyHelp = "W/S drive, A/D turn; arrows head pitch / roll,\nQ/E head heading, Z/X neck lean";
        p.numInputs = NUM_INPUTS; p.inputs = INPUTS;
        p.numParams = (int)paramInfo().size(); p.params = paramInfo().data();
        p.numChannels = NUM_CHANNELS; p.channels = channelInfo().data();
        p.numPlot = 3; p.plot = plot(); p.plotTitle = "Speed, last 10 s"; p.plotUnit = "mm/s"; p.plotRange = 1000;
        p.numReadouts = 9;
        p.cameraDistance = 1.3;
        p.create = create; p.destroy = destroy; p.reset = reset;
        p.get_param = getParam; p.set_param = setParam;
        p.set_inputs = setInputs; p.set_drive_on = setDriveOn; p.set_terrain = setTerrain;
        p.advance = advance; p.get_state = getState; p.read_channels = readChannels; p.readout = readout;
    }
    return &p;
}
