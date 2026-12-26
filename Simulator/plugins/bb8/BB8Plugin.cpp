// The BB-8 plugin (BBSimPlugin.h): BB8Sim with BB8Droid's parameters (BB8Config.h / BB8Droid.cpp), the inputs the
// BB-8 browser simulation reads from a remote (SimBridge's names and default mixes), and telemetry channels in
// the convention of the BB-8 model (apps/models/BB8/model.urdf) and ROS REP-103: x forward, y left, z up, angles
// counter-clockwise about the axis, radians, metres.
//
// BB8Droid doesn't use BBRemotes' parameter registry yet, whose names have at most 17 characters: longer firmware
// names are shortened here (the help text gives the firmware's name) -- a proposal for when it moves.
// The firmware defaults apply (BB8Config.h). Where the browser simulation proposes other values (drive_decel_max
// 4500, roll_shaper_t 2.0) they are noted in the help.
#include "BB8Sim.h"
#include "PluginSupport.h"
#include "BB8Autotune.h"   // BBDroids BB8Droid: the firmware's autotune, plain C++

#include <algorithm>
#include <cstring>
#include <deque>
#include <memory>
#include <string>

using namespace simcore;
using bb8sim::BB8Sim;
using bb8sim::Params;
using bb8sim::D2R;
using bb8sim::R2D;

namespace {

// Firmware parameters the simulation doesn't model: kept only so the parameter list matches the droid
enum NotSim { BODY_ROLL_OFFSET, DOME_PITCH_OFFSET, DOME_HDG_RANGE, DOME_HDG_OFFSET, DOME_HDG_VEL, DOME_ROLL_OFFSET,
              ROLL_DEBUG, ROLL_TORQUE_PCT, DOME_HDG_REVERSE, DOME_ROLL_REVERSE, DOME_PITCH_REVERSE, BODY_ROLL_REVERSE, NUM_NOTSIM };

//! The firmware's defaults where the browser simulation's differ
Params firmwareDefaults() {
    Params p;
    p.driveAccelLimit = 3000; p.driveDecelLimit = 3000; p.rollShaperT = 2.3;
    return p;
}

// The firmware's autotune (BB8Droid BB8Autotune), run against the simulation: it gets the sensor values at 50 Hz and
// drives the droid (speed goal, roll goal) as it would on the droid; its trial and final values go into the
// firmware parameters. AT_ALL runs drive loop, balance and roll one after the other; the _FF variants the balance
// phase with lean feedforward and S-curve (simulator experiment options balFFAccel / balFFSpeed / driveJerk).
enum AutotuneRun { AT_OFF, AT_DRIVE, AT_BALANCE, AT_ROLL, AT_ALL, AT_BALANCE_FF, AT_ALL_FF };

struct Autotune {
    std::unique_ptr<BB8Autotune> at;
    int run = AT_OFF;                 // what was asked for (AT_OFF: nothing running)
    std::deque<BB8Autotune::Phase> todo;
    BB8Autotune::Phase phase = BB8Autotune::IDLE;
    double nextStep = 0, settleUntil = 0, t0 = 0;
    double follow = 0.8;              // balance phase: share of the goal speed to keep (BB8Autotune::Limits::follow)
    std::string status = "not run", last, result;
    int savedMode = -1;               // the drive mode setting before the autotune (it runs in velocity mode)
    BB8Autotune::Command cmd{0, 0};
    double pitchPrev = 0;             // for the pitch rate (the gyro's on the droid)
};
Autotune* g_logTo = nullptr;   // the instance whose autotune is stepping (logging has no context pointer)
double g_logT = 0;

struct Instance {
    Autotune tune;
    BB8Sim sim{firmwareDefaults()};
    double notSim[NUM_NOTSIM] = {0, 0, 90, 0, 100, 0, 0, 90, 1, 1, 0, 0};
    CallbackTerrain terrain;
    bool driveOn = true;
    double domeH = 0;   // dome rotation, degrees, + = to the left (cosmetic: the model has no dome spin)
};

const char* phaseName(BB8Autotune::Phase ph) {
    switch(ph) {
    case BB8Autotune::DRIVE_LOOP: return "drive loop"; case BB8Autotune::BALANCE: return "balance";
    case BB8Autotune::ROLL: return "roll"; case BB8Autotune::BALANCE_FF: return "balance + feedforward"; case BB8Autotune::DONE: return "done"; case BB8Autotune::ABORTED: return "aborted";
    default: return "idle";
    }
}
void autotuneLog(const char* line) {
    if(!g_logTo) return;
    printf("Autotune [%6.1f s] %s\n", g_logT, line);
    fflush(stdout);
    g_logTo->last = line;
}
BB8Autotune::Params tunedParams(const Params& p) {
    return {float(p.driveSpeedKp), float(p.driveSpeedKi), float(p.balKp), float(p.balKd), float(p.driveAccelLimit),
            float(p.driveDecelLimit), float(p.rollKp), float(p.rollKi), float(p.rollKd), float(p.balFFAccel), float(p.balFFSpeed),
            float(p.driveJerk)};
}
void applyTuned(BB8Sim& sim, const BB8Autotune::Params& a) {
    sim.p.driveSpeedKp = a.driveKp; sim.p.driveSpeedKi = a.driveKi; sim.p.balKp = a.balKp; sim.p.balKd = a.balKd;
    sim.p.driveAccelLimit = a.accel; sim.p.driveDecelLimit = a.decel; sim.p.rollKp = a.rollKp; sim.p.rollKi = a.rollKi; sim.p.rollKd = a.rollKd;
    sim.p.balFFAccel = a.ffAccel; sim.p.balFFSpeed = a.ffSpeed; sim.p.driveJerk = a.jerk;
    sim.applyParams();
}
void autotuneRelease(Instance& in) {   // back to the remote / keyboard
    in.sim.input.vel = 0; in.sim.input.roll = 0;
    if(in.tune.savedMode >= 0) { in.sim.p.driveMode = bb8sim::DriveMode(in.tune.savedMode); in.tune.savedMode = -1; }
    in.sim.input.driveOn = in.driveOn;
}
void autotuneStop(Instance& in, const char* why) {
    Autotune& t = in.tune;
    if(t.run == AT_OFF) return;
    if(t.at && (t.phase == BB8Autotune::DRIVE_LOOP || t.phase == BB8Autotune::BALANCE || t.phase == BB8Autotune::ROLL)) t.status = why;
    t.run = AT_OFF; t.todo.clear(); t.at.reset(); t.phase = BB8Autotune::IDLE;
    autotuneRelease(in);
}
// next phase from the list: 2 s to settle first
void autotuneNext(Instance& in) {
    Autotune& t = in.tune;
    if(t.todo.empty()) { t.run = AT_OFF; t.at.reset(); autotuneRelease(in); return; }
    BB8Autotune::Phase ph = t.todo.front(); t.todo.pop_front();
    in.sim.input.vel = in.sim.input.roll = 0;
    in.sim.input.driveOn = true;
    t.phase = ph; t.settleUntil = in.sim.t + 2.0; t.nextStep = t.settleUntil;
    t.at.reset(new BB8Autotune(autotuneLog, float(in.sim.p.R * 1000), float(in.sim.p.domeShellL * 1000)));
    t.pitchPrev = in.sim.pitchDeg();
    t.at->limits.follow = float(t.follow);
    t.status = std::string(phaseName(ph)) + ": settling";
}
void autotuneStart(Instance& in, int run) {
    autotuneStop(in, "stopped");
    if(run <= AT_OFF || run > AT_ALL_FF) return;
    Autotune& t = in.tune;
    t.run = run; t.t0 = in.sim.t; t.last.clear(); t.result.clear();
    // velocity mode: the autotune commands speeds; auto position would move the droid between its trials
    t.savedMode = in.sim.p.driveMode; in.sim.p.driveMode = bb8sim::MODE_VEL;
    bool all = run == AT_ALL || run == AT_ALL_FF;
    if(run == AT_DRIVE || all) t.todo.push_back(BB8Autotune::DRIVE_LOOP);
    if(run == AT_BALANCE || run == AT_ALL) t.todo.push_back(BB8Autotune::BALANCE);
    if(run == AT_BALANCE_FF || run == AT_ALL_FF) t.todo.push_back(BB8Autotune::BALANCE_FF);
    if(run == AT_ROLL || all) t.todo.push_back(BB8Autotune::ROLL);
    printf("Autotune started (%s)\n", all ? "all three phases" : phaseName(t.todo.front()));
    autotuneNext(in);
}
// one 50 Hz step of the autotune
void autotuneStep(Instance& in) {
    Autotune& t = in.tune;
    BB8Sim& d = in.sim;
    if(!t.at) return;
    if(t.at->phase() == BB8Autotune::IDLE) {   // settled: start the phase with the present values
        t.at->start(t.phase, tunedParams(d.p));
        t.status = std::string(phaseName(t.phase)) + ": running";
    }
    g_logTo = &t; g_logT = d.t - t.t0;
    double pitchRate = (d.pitchDeg() - t.pitchPrev) / 0.02; t.pitchPrev = d.pitchDeg();
    BB8Autotune::Sensors s{float(d.t), float(d.encSpeedFilt), float(d.encPos), float(d.pitchDeg()), float(d.leanDeg()),
                           float(d.pwm), float(d.velRamped), float(d.rollLoad), float(d.rampAcc), float(pitchRate),
                           float(d.headPitchDeg() - d.pitchDeg())};
    t.cmd = t.at->step(s);
    g_logTo = nullptr;
    if(t.at->paramsChanged()) applyTuned(d, t.at->params());
    d.input.vel = t.cmd.vel / d.p.driveSpeedMax;
    d.input.roll = t.cmd.rollGoal / d.p.rollAngleMax;
    BB8Autotune::Phase ph = t.at->phase();
    if(ph == BB8Autotune::DONE || ph == BB8Autotune::ABORTED) {
        const BB8Autotune::Params& r = t.at->params();
        char b[200];
        snprintf(b, sizeof b, "drive kp %.3f ki %.2f | bal kp %.1f kd %.2f | accel %.0f jerk %.0f ff %.1f / %.1f | roll kp %.2f ki %.2f kd %.2f",
                 r.driveKp, r.driveKi, r.balKp, r.balKd, r.accel, r.jerk, r.ffAccel, r.ffSpeed, r.rollKp, r.rollKi, r.rollKd);
        t.result = b;
        t.status = std::string(phaseName(t.phase)) + (ph == BB8Autotune::DONE ? ": done" : ": aborted");
        printf("Autotune %s after %.1f s: %s\n", t.status.c_str(), d.t - t.t0, b);
        fflush(stdout);
        if(ph == BB8Autotune::ABORTED) t.todo.clear();
        autotuneNext(in);
    }
}

// ---- inputs: as the BB-8 browser simulation reads them from SimBridge (apps/SimBridge/src/SimBridgeCore.h):
// vel -> drive, turn -> body lean, headP/headR -> dome pitch/roll (unscaled, +-1 = +-180 servo degrees, as in the
// firmware), headH -> dome rotation (cosmetic)
#define I_CEN {-100, -50, 0, 50, 100}
const BBSimInput INPUTS[] = {
    // keyboard (and on-screen sticks): W / S drive, A / D lean; up / down arrows dome forward / back, left / right dome
    // roll, Q / E dome rotation (E: right, the model's dome heading + = left). The plugin negates the head inputs (D-O's
    // conventions), so pitch and roll keys are inverted. Without a remote, full deflection = the dome's range.
    {"turn", 0, I_CEN, 1, BBSIM_KEY_AD, 2},
    {"vel", 1, I_CEN, 1, BBSIM_KEY_WS, 1},
    {"headP", 2, I_CEN, 0, BBSIM_KEY_UPDOWN | BBSIM_KEY_INVERT, 1},
    {"headR", 3, I_CEN, 0, BBSIM_KEY_LEFTRIGHT | BBSIM_KEY_INVERT, 1},
    {"headH", 4, I_CEN, 0, BBSIM_KEY_QE, 1},
};
enum { IN_TURN, IN_VEL, IN_HEADP, IN_HEADR, IN_HEADH, NUM_INPUTS };

// ---- parameters
using Def = ParamDef<Instance>;
const Params FW = firmwareDefaults();

Def fw(const char* group, const char* name, double Params::* f, double lo, double hi, double step, const char* help) {
    return {{group, name, nullptr, "", help, BBSIM_FIRMWARE, BBSIM_FLOAT, lo, hi, step, FW.*f, nullptr, 1},
            [f](const Instance& s) { return s.sim.p.*f; },
            [f](Instance& s, double v) { s.sim.p.*f = v; s.sim.applyParams(); }};
}
Def fwBool(const char* group, const char* name, bool Params::* f, const char* help) {
    return {{group, name, nullptr, "", help, BBSIM_FIRMWARE, BBSIM_BOOL, 0, 1, 1, FW.*f ? 1.0 : 0.0, nullptr, 1},
            [f](const Instance& s) { return s.sim.p.*f ? 1.0 : 0.0; },
            [f](Instance& s, double v) { s.sim.p.*f = v != 0; }};
}
Def notSim(const char* group, const char* name, NotSim i, int type, double lo, double hi, double step, const char* help) {
    return {{group, name, nullptr, "", help, BBSIM_FIRMWARE, type, lo, hi, step, Instance().notSim[i], nullptr, 0},
            [i](const Instance& s) { return s.notSim[i]; },
            [i](Instance& s, double v) { s.notSim[i] = v; }};
}
Def phys(const char* section, const char* key, const char* label, double Params::* f, double lo, double hi, double step, const char* unit) {
    return {{section, key, label, unit, "", BBSIM_PHYSICS, BBSIM_FLOAT, lo, hi, step, FW.*f, nullptr, 1},
            [f](const Instance& s) { return s.sim.p.*f; },
            [f](Instance& s, double v) { s.sim.p.*f = v; s.sim.applyParams(); }};
}
Def physBool(const char* section, const char* key, const char* label, bool Params::* f) {
    return {{section, key, label, "", "", BBSIM_PHYSICS, BBSIM_BOOL, 0, 1, 1, FW.*f ? 1.0 : 0.0, nullptr, 1},
            [f](const Instance& s) { return s.sim.p.*f ? 1.0 : 0.0; },
            [f](Instance& s, double v) { s.sim.p.*f = v != 0; }};
}

std::vector<Def> makeParams() {
    using P = Params;
    std::vector<Def> d = {
        fw("drive", "drive_speed_max", &P::driveSpeedMax, 100, 3000, 50, "Max speed for drive controller (mm/s)"),
        fw("drive", "drive_deadband", &P::driveSpeedDeadband, 0, 0.2, 0.005, "Deadband for drive speed controller (firmware: drive_speed_deadband)"),
        fw("drive", "drive_accel_max", &P::driveAccelLimit, 0, 6000, 50, "Ramp on the remote speed setpoint in mm/s^2 (0 = off)"),
        fw("drive", "drive_decel_max", &P::driveDecelLimit, 0, 8000, 50, "Ramp while braking in mm/s^2 (0 = same as drive_accel_max). The browser simulation proposes 4500"),
        fw("drive", "drive_speed_kp", &P::driveSpeedKp, 0, 0.5, 0.005, "Proportional constant for drive speed controller"),
        fw("drive", "drive_speed_ki", &P::driveSpeedKi, 0, 2, 0.01, "Integral constant for drive speed controller"),
        fw("drive", "drive_speed_kd", &P::driveSpeedKd, 0, 0.1, 0.001, "Derivative constant for drive speed controller"),
        fw("drive", "drive_speed_imax", &P::driveIBound, 0, 255, 1, "Max I share of the drive speed controller in PWM (bounds ki*errI)"),
        fw("drive", "bal_kp", &P::balKp, 0, 80, 0.5, "Proportional constant for drive balance controller"),
        fw("drive", "bal_ki", &P::balKi, 0, 30, 0.5, "Integral constant for drive balance controller"),
        fw("drive", "bal_kd", &P::balKd, 0, 5, 0.05, "Derivative constant for drive balance controller"),
    };
    d.push_back({{"drive", "auto_pos_control", nullptr, "", "Automatically switch to position control",
                  BBSIM_FIRMWARE, BBSIM_BOOL, 0, 1, 1, 0, nullptr, 1},
                 [](const Instance& s) { return s.sim.p.driveMode == bb8sim::MODE_AUTOPOS ? 1.0 : 0.0; },
                 [](Instance& s, double v) {
                     if(v != 0) s.sim.p.driveMode = bb8sim::MODE_AUTOPOS;
                     else if(s.sim.p.driveMode == bb8sim::MODE_AUTOPOS) s.sim.p.driveMode = bb8sim::MODE_VEL;
                 }});
    for(Def x: {
        fw("drive", "auto_pos_kp", &P::autoPosKp, 0, 20, 0.1, "Proportional constant for auto position PID controller"),
        fw("drive", "auto_pos_ki", &P::autoPosKi, 0, 5, 0.05, "Integrative constant for auto position PID controller"),
        fw("drive", "auto_pos_kd", &P::autoPosKd, 0, 2, 0.01, "Derivative constant for auto position PID controller"),
        fw("drive", "auto_pos_maxspeed", &P::autoPosMaxSpeed, 0, 500, 5, "Auto position: switch only below this measured speed in mm/s (0 = no condition) (firmware: auto_pos_max_speed)"),
        fw("drive", "auto_pos_max_wait", &P::autoPosMaxWait, 0, 5, 0.1, "Auto position: switch at the latest this many seconds after the 500 ms delay"),
        fw("drive", "pos_kp", &P::posKp, 0, 10, 0.05, "Proportional constant for position PID controller"),
        fw("drive", "pos_ki", &P::posKi, 0, 5, 0.05, "Integrative constant for position PID controller"),
        fw("drive", "pos_kd", &P::posKd, 0, 2, 0.01, "Derivative constant for position PID controller"),

        fw("roll", "roll_kp", &P::rollKp, 0, 3, 0.05, "Roll controller P gain (deg body tilt per deg roll error)"),
        fw("roll", "roll_ki", &P::rollKi, 0, 3, 0.05, "Roll controller I gain (deg body tilt per deg*s roll error)"),
        fw("roll", "roll_kd", &P::rollKd, 0, 2, 0.01, "Roll controller damping on gyro roll rate (deg body tilt per deg/s)"),
        fw("roll", "roll_kff", &P::rollKff, 0, 1.5, 0.05, "Roll controller feedforward from roll goal (1.0 = like roll_direct)"),
        fw("roll", "roll_kd_speed", &P::rollKdSpeed, 0, 3000, 50, "Roll: above this speed (mm/s), roll_kd is scaled by roll_kd_speed/|speed| (0 = off)"),
        fw("roll", "roll_imax", &P::rollIMax, 0, 200, 1, "Max integral error for roll controller"),
        fw("roll", "roll_ibleed_tau", &P::rollIBleed, 0, 3, 0.05, "Roll: time constant for bleeding the I state when returning towards zero (0 = off)"),
        fw("roll", "roll_return_win", &P::rollReturnWindow, 0, 5, 0.1, "Roll: seconds after a stick move towards center during which the I bleed is active (firmware: roll_return_window)"),
    }) d.push_back(x);
    d.push_back({{"roll", "roll_shaper", nullptr, "", "Roll goal input shaper: 0 = off, 1 = ZV, 2 = ZVD", BBSIM_FIRMWARE, BBSIM_INT, 0, 2, 1, 0, nullptr, 1},
                 [](const Instance& s) { return double(s.sim.p.rollShaper); },
                 [](Instance& s, double v) { s.sim.p.rollShaper = std::max(0, std::min(2, int(lround(v)))); }});
    for(Def x: {
        fw("roll", "roll_shaper_t", &P::rollShaperT, 0, 4, 0.05, "Roll goal input shaper period in seconds (max 4). The browser simulation uses 2.0"),
        fw("roll", "roll_angle_max", &P::rollAngleMax, 0, 30, 0.5, "Maximum roll angle settable by remote"),
        fwBool("roll", "roll_direct", &P::rollDirect, "Set to true for direct roll servo control, false for PID control"),
        fwBool("roll", "roll_inhibit", &P::rollInhibit, "Set to true to inhibit roll controller output (but continue updating, for debugging)"),
        notSim("roll", "roll_debug", ROLL_DEBUG, BBSIM_BOOL, 0, 1, 1, "Set to true to debug roll controller"),
        notSim("roll", "roll_torque_pct", ROLL_TORQUE_PCT, BBSIM_FLOAT, 0, 100, 1, "Abort roll motion if this percentage of torque is exceeded (firmware: roll_torque_percent)"),
        fw("roll", "body_roll_range", &P::bodyRollRange, 0, 40, 0.5, "Body roll servo plus-minus range"),
        notSim("roll", "body_roll_offset", BODY_ROLL_OFFSET, BBSIM_FLOAT, -20, 20, 0.5, "Body roll servo offset"),
        fw("roll", "body_roll_vel", &P::bodyRollVel, 0, 1000, 10, "Velocity for roll servo (Dynamixel units)"),
        fw("roll", "body_roll_accel", &P::bodyRollAccel, 0, 200, 1, "Acceleration for roll servo (Dynamixel units)"),
        notSim("roll", "body_roll_rev", BODY_ROLL_REVERSE, BBSIM_BOOL, 0, 1, 1, "Reverse the body roll servo (firmware: body_roll_servo_reverse)"),

        fw("dome", "dome_pitch_range", &P::domePitchRange, 0, 90, 1, "Dome pitch plus-minus range at the dome (after the 2:1 Bowden), degrees"),
        notSim("dome", "dome_pitch_offset", DOME_PITCH_OFFSET, BBSIM_FLOAT, -20, 20, 0.5, "Dome pitch servo offset"),
        fw("dome", "dome_pitch_vel", &P::domePitchVel, 0, 1000, 10, "Velocity for dome pitch servo (Dynamixel units)"),
        notSim("dome", "dome_pitch_rev", DOME_PITCH_REVERSE, BBSIM_BOOL, 0, 1, 1, "Reverse the dome pitch servo (firmware: dome_pitch_servo_reverse)"),
        fw("dome", "dome_roll_range", &P::domeRollRange, 0, 45, 1, "Dome roll plus-minus range at the dome (after the 2:1 Bowden), degrees"),
        notSim("dome", "dome_roll_offset", DOME_ROLL_OFFSET, BBSIM_FLOAT, -20, 20, 0.5, "Dome roll servo offset"),
        fw("dome", "dome_roll_vel", &P::domeRollVel, 0, 1000, 10, "Velocity for dome roll servo (Dynamixel units)"),
        notSim("dome", "dome_roll_rev", DOME_ROLL_REVERSE, BBSIM_BOOL, 0, 1, 1, "Reverse the dome roll servo (firmware: dome_roll_servo_reverse)"),
        notSim("dome", "dome_hdg_range", DOME_HDG_RANGE, BBSIM_FLOAT, 0, 180, 1, "Dome heading servo plus-minus range (firmware: dome_heading_range)"),
        notSim("dome", "dome_hdg_offset", DOME_HDG_OFFSET, BBSIM_FLOAT, -45, 45, 0.5, "Dome heading servo offset (firmware: dome_heading_offset)"),
        notSim("dome", "dome_hdg_vel", DOME_HDG_VEL, BBSIM_FLOAT, 0, 1000, 10, "Velocity for dome heading servo (firmware: dome_heading_vel)"),
        notSim("dome", "dome_hdg_rev", DOME_HDG_REVERSE, BBSIM_BOOL, 0, 1, 1, "Reverse the dome heading servo (firmware: dome_heading_servo_reverse)"),
        fw("dome", "dome_remote_rate", &P::domeRemoteRate, 0, 300, 5, "Slew limit on the remote dome pitch/roll command in deg/s around the sphere center (0 = off)"),
        fw("dome", "dome_accel_tau", &P::domeAccelTau, 0, 3, 0.05, "Low-pass time constant (s) on commanded acceleration for fa_accel_to_dome"),
        fwBool("dome", "dome_comp_remote", &P::domeCompRemoteOnly, "fa_dome_pitch_wt acts only on the remote share of dome pitch (firmware: dome_comp_remote_only)"),

        fw("fa", "fa_speed_to_dome", &P::faSpeedSPToDome, -0.05, 0.05, 0.001, "Dome pitch (servo deg) per mm/s of speed setpoint (firmware: fa_speed_sp_to_dome)"),
        fw("fa", "fa_roll_to_dome", &P::faRollSPToDome, -2, 2, 0.05, "Dome roll per deg of roll setpoint (firmware: fa_roll_sp_to_dome)"),
        fw("fa", "fa_dome_pitch_wt", &P::faDomePitchToWeight, -2, 2, 0.01, "Balance setpoint shift (deg pendulum) per deg of measured dome pitch around sphere center (0 = off) (firmware: fa_dome_pitch_to_weight)"),
        fw("fa", "fa_dome_roll_wt", &P::faDomeRollToWeight, -2, 2, 0.01, "Counterweight tilt per degree of measured dome roll, both around sphere center (0 = off) (firmware: fa_dome_roll_to_weight)"),
        fw("fa", "fa_accel_to_dome", &P::faAccelToDome, -40, 40, 0.5, "Dome pitch (deg around sphere center) per m/s^2 commanded acceleration (0 = off)"),
        fw("fa", "fa_dome_sp_accel", &P::faDomeSPAccel, -0.1, 0.1, 0.001, "Dome pitch (servo deg) per mm/s of speed error, setpoint minus measured (0 = off)"),
    }) d.push_back(x);

    // ---- simulator controls
    d.push_back({{"Drive", "drive_mode", "Mode", "", "Velocity (firmware default), position (stick = position offset), or velocity with auto position after 500 ms idle (auto_pos_control)",
                  BBSIM_CONTROL, BBSIM_CHOICE, 0, 2, 1, bb8sim::MODE_VEL, "Velocity|Position|Auto position", 1},
                 [](const Instance& s) { return double(s.sim.p.driveMode); },
                 [](Instance& s, double v) { int m = int(v); if(m >= 0 && m <= 2) s.sim.p.driveMode = bb8sim::DriveMode(m); }});
    d.push_back({{"Drive", "autotune", "Autotune", "", "The firmware's autotune (BB8Droid BB8Autotune) against this simulation: drive loop (speed kp up "
                  "to chatter, then ki), balance (kp / kd for the least swing at the chosen share of the goal speed), roll (kp / ki / kd for "
                  "the fastest settling, standing). The + feedforward variants tune the balance with lean feedforward and S-curve "
                  "(the experiment options balFFAccel / balFFSpeed / driveJerk): lean fit, then ramp levels with balance kp / kd and "
                  "jerk, within a dome magnet load limit. Drives the droid itself in velocity mode; results go into the parameters. "
                  "Reset starts it again, Off or drive off stops it. Progress on the console and in the readouts.",
                  BBSIM_CONTROL, BBSIM_CHOICE, 0, 6, 1, AT_OFF,
                  "Off|Drive loop|Balance|Roll|All three|Balance + feedforward|All three + feedforward", 1},
                 [](const Instance& s) { return double(s.tune.run); },
                 [](Instance& s, double v) { int r = int(v); if(r == AT_OFF) autotuneStop(s, "stopped"); else if(r != s.tune.run) autotuneStart(s, r); }});
    d.push_back({{"Drive", "autotune_speed", "Autotune: speed share", "", "Balance phase: the share of the goal speed BB-8 must still reach. "
                  "The balance kp trades swing for speed (more kp: less swing, but the balance loop holds BB-8 back more)",
                  BBSIM_CONTROL, BBSIM_FLOAT, 0.5, 0.98, 0.01, 0.8, nullptr, 1},
                 [](const Instance& s) { return s.tune.follow; },
                 [](Instance& s, double v) { s.tune.follow = v; if(s.tune.at) s.tune.at->limits.follow = float(v); }});

    // ---- physics (private to the simulator)
    static std::string groundChoices;
    for(int i = 0; i < bb8sim::NUM_GROUNDS; i++) groundChoices += std::string(i ? "|" : "") + bb8sim::GROUNDS[i].label;
    d.push_back({{"Ground", "ground", "Ground", "", "Floor presets: rolling resistance, constant and viscous part",
                  BBSIM_PHYSICS, BBSIM_CHOICE, -1, bb8sim::NUM_GROUNDS - 1, 1, 0, groundChoices.c_str(), 1},
                 [](const Instance& s) {
                     for(int i = 0; i < bb8sim::NUM_GROUNDS; i++)
                         if(fabs(s.sim.p.crr - bb8sim::GROUNDS[i].crr) < 1e-9 && fabs(s.sim.p.cRoll - bb8sim::GROUNDS[i].cRoll) < 1e-9) return double(i);
                     return -1.0;
                 },
                 [](Instance& s, double v) {
                     int i = int(v);
                     if(i >= 0 && i < bb8sim::NUM_GROUNDS) { s.sim.p.crr = bb8sim::GROUNDS[i].crr; s.sim.p.cRoll = bb8sim::GROUNDS[i].cRoll; }
                 }});
    for(Def x: {
        phys("Ground", "crr", "Rolling resistance, constant (x weight)", &P::crr, 0, 0.1, 0.005, ""),
        phys("Ground", "cRoll", "Rolling resistance, viscous", &P::cRoll, 0, 20, 0.1, "N/(m/s)"),
        phys("Ground", "inclineX", "Incline, uphill ahead (start direction)", &P::inclineX, -15, 15, 0.5, "deg"),
        phys("Ground", "inclineY", "Incline, uphill to the right", &P::inclineY, -15, 15, 0.5, "deg"),
        phys("Masses", "mp", "Pendulum mass (batteries, motor, servo)", &P::mp, 1, 10, 0.05, "kg"),
        phys("Masses", "l", "Pendulum below the sphere centre", &P::l, 0.05, 0.25, 0.001, "m"),
        phys("Masses", "mh", "Head mass", &P::mh, 0.2, 3, 0.05, "kg"),
        phys("Masses", "L", "Head CoM above the sphere centre", &P::L, 0.2, 0.45, 0.001, "m"),
        phys("Masses", "ms", "Sphere shell mass", &P::ms, 0.5, 8, 0.05, "kg"),
        phys("Masses", "domeShellMass", "Outer dome shell mass (magnets)", &P::domeShellMass, 0.1, 2, 0.05, "kg"),
        phys("Masses", "domeShellL", "Dome shell CoM above the centre", &P::domeShellL, 0.2, 0.45, 0.001, "m"),
        phys("Masses", "domeHoldG", "Magnet hold (x shell weight)", &P::domeHoldG, 0.3, 3, 0.05, ""),
        phys("Mechanics", "R", "Sphere radius", &P::R, 0.1, 0.4, 0.001, "m"),
        phys("Mechanics", "bBear", "Drive bearing friction", &P::bBear, 0, 0.5, 0.005, "Nm/(rad/s)"),
        physBool("Mechanics", "turning", "Cornering (yaw from axle lean)", &P::turning),
        physBool("Mechanics", "gyroscopic", "Gyroscopic torque of the spinning shell in turns", &P::gyroscopic),
        phys("Motors and servos", "tauStall", "Drive motor stall torque", &P::tauStall, 5, 80, 0.5, "Nm"),
        phys("Motors and servos", "vNoLoad", "Drive no-load speed at PWM 255", &P::vNoLoad, 500, 5000, 50, "mm/s"),
        phys("Motors and servos", "servoStall", "Servo stall torque", &P::servoStall, 0.5, 12, 0.1, "Nm"),
        phys("Motors and servos", "servoNoLoad", "Servo no-load speed", &P::servoNoLoad, 10, 120, 1, "rpm"),
        phys("Motors and servos", "servoF", "Servo position loop bandwidth", &P::servoF, 0.5, 15, 0.1, "Hz"),
        phys("Motors and servos", "servoZeta", "Servo position loop damping", &P::servoZeta, 0.1, 2, 0.05, ""),
        physBool("Sensors", "encoderQuantize", "Encoder quantisation", &P::encoderQuantize),
        phys("Sensors", "rollRateCutoff", "Gyro roll rate low-pass (firmware 15)", &P::rollRateCutoff, 1, 50, 0.5, "Hz"),
        phys("Sensors", "imuFilterCutoff", "IMU low-pass (firmware 100)", &P::imuFilterCutoff, 1, 200, 1, "Hz"),
        phys("Firmware constants", "rollReduction", "Roll servo deg per pendulum deg (firmware 1)", &P::rollReduction, 0.5, 5, 0.01, ""),
        phys("Firmware constants", "domePitchRed", "Dome pitch servo deg per dome deg (firmware 2)", &P::domePitchReduction, 0.5, 5, 0.05, ""),
        phys("Firmware constants", "faDomeAnnealTime", "Head anneal time (firmware 0.5)", &P::faDomeAnnealTime, 0, 3, 0.05, "s"),
        phys("Firmware constants", "faDomeAnnealDelay", "Head anneal delay (firmware 0.3)", &P::faDomeAnnealDelay, 0, 3, 0.05, "s"),
        phys("Firmware constants", "autoPosDelay", "Auto position after idle (firmware 0.5)", &P::autoPosDelay, 0, 3, 0.05, "s"),
        phys("Firmware constants", "posStickRange", "DRIVE_POS offset at full stick (firmware 1000)", &P::posStickRange, 100, 3000, 50, "mm"),
        phys("Firmware constants", "domePitchAccel", "Dome pitch servo accel (0: 3000 deg/s2)", &P::domePitchAccel, 0, 200, 1, "DXL"),
        phys("Firmware constants", "domeRollAccel", "Dome roll servo accel (0: 3000 deg/s2)", &P::domeRollAccel, 0, 200, 1, "DXL"),
        phys("Experiments (not in the firmware)", "faPitchToDome", "Dome pitch on IMU pitch", &P::faPitchToDome, -2, 2, 0.05, ""),
        phys("Experiments (not in the firmware)", "domeLeanSP", "Dome lean over the ground on the speed setpoint (+ = into the motion)", &P::domeLeanSP, -20, 20, 0.5, "deg/(m/s)"),
        phys("Experiments (not in the firmware)", "domeLeanSpeed", "Dome lean over the ground on the encoder speed (+ = into the motion)", &P::domeLeanSpeed, -20, 20, 0.5, "deg/(m/s)"),
        phys("Experiments (not in the firmware)", "domeLeanTau", "Low-pass on the encoder speed for domeLeanSpeed", &P::domeLeanTau, 0, 2, 0.05, "s"),
        phys("Experiments (not in the firmware)", "leanBudget", "Lean budget: acceleration limited so that the expected pendulum lean (balFFAccel, balFFSpeed) stays within it (0 = off)", &P::leanBudget, 0, 40, 0.5, "deg"),
        physBool("Experiments (not in the firmware)", "domeLeanToWeight", "Balance compensates the dome lean (as a head movement from the remote)", &P::domeLeanToWeight),
        phys("Experiments (not in the firmware)", "domeWorldMax", "Dome shear limiter: max apparent tilt (0 = off)", &P::domeWorldMax, 0, 30, 0.5, "deg"),
        physBool("Experiments (not in the firmware)", "domeLeanCenter", "Shear limiter centred on the shear-free attitude", &P::domeLeanCenter),
        phys("Experiments (not in the firmware)", "faStaticPitchDome", "Dome on slow IMU pitch", &P::faStaticPitchToDome, -2, 2, 0.05, ""),
        phys("Experiments (not in the firmware)", "faStaticRollDome", "Dome on slow pendulum tilt", &P::faStaticRollToDome, -2, 2, 0.05, ""),
        phys("Experiments (not in the firmware)", "domeStaticTau", "Slow attitude low-pass", &P::domeStaticTau, 0.1, 10, 0.1, "s"),
        phys("Experiments (not in the firmware)", "staticRollGate", "Slow roll only below this roll goal", &P::staticRollGate, 0, 10, 0.1, "deg"),
        phys("Experiments (not in the firmware)", "driveJerk", "S-curve on the speed ramp (0 = off)", &P::driveJerk, 0, 20000, 100, "mm/s^3"),
        phys("Experiments (not in the firmware)", "balFFAccel", "Balance goal: lean per ramp acceleration", &P::balFFAccel, 0, 20, 0.1, "deg/(m/s^2)"),
        phys("Experiments (not in the firmware)", "balFFSpeed", "Balance goal: lean per ramp speed", &P::balFFSpeed, 0, 15, 0.1, "deg/(m/s)"),
        phys("Experiments (not in the firmware)", "balStaticPitch", "Balance setpoint on slow IMU pitch", &P::balStaticPitch, -2, 2, 0.05, ""),
        physBool("Experiments (not in the firmware)", "autoShareClamp", "Clamp the automatic head share to the servo range", &P::autoShareClamp),
        phys("Experiments (not in the firmware)", "rollGoalRamp", "Ramp on the roll setpoint (0 = off)", &P::rollGoalRamp, 0, 100, 1, "deg/s"),
        phys("Experiments (not in the firmware)", "rollKpReturn", "Roll Kp on the way back (0 = roll_kp)", &P::rollKpReturn, 0, 3, 0.05, ""),
        phys("Experiments (not in the firmware)", "rollKiReturn", "Roll Ki on the way back (0 = roll_ki)", &P::rollKiReturn, 0, 3, 0.05, ""),
    }) d.push_back(x);
    return d;
}

const std::vector<Def>& params() { static std::vector<Def> p = makeParams(); return p; }
const std::vector<BBSimParam>& paramInfo() { static std::vector<BBSimParam> p = paramInfos(params()); return p; }

// ---- telemetry channels (units: BBRTelemetry.h)
enum { U_NONE = 0, U_RAD, U_RAD_S, U_DEG, U_DEG_S, U_M, U_M_S, U_M_S2, U_MM, U_MM_S, U_A, U_V, U_W, U_NM, U_PERCENT, U_PWM };
struct Channel { BBSimChannel info; double (*get)(const Instance&); };
const Channel CHANNELS[] = {
    // Base: where the droid is and where it heads (odometry over ground, from the start); roll = the axle's lean,
    // + = leaning to the right
    {{"base", "x", U_M, 0.01f}, [](const Instance& s) { return s.sim.wX; }},
    {{"base", "y", U_M, 0.01f}, [](const Instance& s) { return -s.sim.wZ; }},
    {{"base", "yaw", U_RAD, 0.001f}, [](const Instance& s) { return wrapPi(-s.sim.psi); }},
    {{"base", "speed", U_M_S, 0.001f}, [](const Instance& s) { return s.sim.pqd[0]; }},
    {{"base", "yaw_rate", U_RAD_S, 0.001f}, [](const Instance& s) { return -s.sim.psiDot; }},
    {{"base", "roll", U_RAD, 0.001f}, [](const Instance& s) { return s.sim.leanDeg() * D2R; }},
    // Body: the frame with the pendulum (IMU), + = top forward (nose down); the roll servo and its load
    {{"body", "pitch", U_RAD, 0.001f}, [](const Instance& s) { return -s.sim.pitchDeg() * D2R; }},
    {{"body", "pitch_rate", U_RAD_S, 0.001f}, [](const Instance& s) { return -s.sim.pqd[1]; }},
    {{"body", "tilt_goal", U_DEG, 0.01f}, [](const Instance& s) { return s.sim.tilt; }},
    {{"body", "roll_servo", U_DEG, 0.01f}, [](const Instance& s) { return s.sim.rollServo.pos - 180; }},
    {{"body", "roll_load", U_PERCENT, 0.1f}, [](const Instance& s) { return s.sim.rollLoad * 100; }},
    // Drive: the ball's rotation (rolling forward = +), encoder speed, motor command, speed setpoints
    {{"drive", "ball_ang", U_RAD, 0.001f}, [](const Instance& s) { return wrapPi(s.sim.pq[0] / s.sim.p.R); }},
    {{"drive", "enc_speed", U_M_S, 0.001f}, [](const Instance& s) { return s.sim.encSpeedFilt / 1000; }},
    {{"drive", "pwm", U_PWM, 1.0f}, [](const Instance& s) { return s.sim.pwm; }},
    {{"drive", "vel_setpoint", U_M_S, 0.001f}, [](const Instance& s) { return s.sim.bal.offset / 1000; }},
    {{"drive", "vel_cmd", U_M_S, 0.001f}, [](const Instance& s) { return s.sim.speedSP / 1000; }},
    // Dome: absolute attitude about the sphere centre (pitch + = forward, roll + = to the right, heading + = to the
    // left), the servos, and the magnets' shear in % of their hold
    {{"dome", "pitch", U_RAD, 0.001f}, [](const Instance& s) { return s.sim.headPitchDeg() * D2R; }},
    {{"dome", "roll", U_RAD, 0.001f}, [](const Instance& s) { return s.sim.headRollDeg() * D2R; }},
    {{"dome", "heading", U_RAD, 0.001f}, [](const Instance& s) { return s.domeH * D2R; }},
    {{"dome", "pitch_servo", U_DEG, 0.01f}, [](const Instance& s) { return s.sim.domePServo.pos - 180; }},
    {{"dome", "roll_servo", U_DEG, 0.01f}, [](const Instance& s) { return s.sim.domeRServo.pos - 180; }},
    {{"dome", "shear", U_PERCENT, 0.1f}, [](const Instance& s) { return s.sim.shearUse * 100; }},
    // Controller internals
    {{"ctrl", "mode", U_NONE, 1.0f}, [](const Instance& s) { return double(s.sim.driveState); }},
    {{"ctrl", "roll_goal", U_DEG, 0.01f}, [](const Instance& s) { return s.sim.roll.goal; }},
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
// A running (requested) autotune starts again from the beginning; Off stops it
void reset(BBSimInstance* s) {
    Instance& in = *I(s);
    int run = in.tune.run;
    autotuneStop(in, "restarted (reset)");
    in.sim.reset();
    in.sim.input.driveOn = in.driveOn;
    in.domeH = 0;
    if(run != AT_OFF) autotuneStart(in, run);
}
double getParam(BBSimInstance* s, int i) { return i >= 0 && i < (int)params().size() ? params()[i].get(*I(s)) : 0; }
void setParam(BBSimInstance* s, int i, double v) { if(i >= 0 && i < (int)params().size()) params()[i].set(*I(s), v); }

// As the browser simulation with a remote: head angles unscaled (+-1 = +-180 servo degrees) and negated (the
// bridge's inputs use D-O's sign conventions); the dome follows the remote while it sends (button 3 held) and
// anneals back to the front when it stops
void setInputs(BBSimInstance* s, const double* v, int remote) {
    Instance& st = *I(s);
    bb8sim::Input& in = st.sim.input;
    if(st.tune.run == AT_OFF) { in.vel = clamp1(v[IN_VEL]); in.roll = clamp1(v[IN_TURN]); }   // else the autotune drives
    // a remote's head stick is unscaled (+-1 = +-180 servo degrees, as the firmware); keyboard and on-screen sticks
    // span the dome's range, as the browser simulation's pad
    double sp = remote ? 180 : st.sim.p.domePitchRange * st.sim.p.domePitchReduction, sr = remote ? 180 : st.sim.p.domeRollRange * 2;
    in.headP = -clamp1(v[IN_HEADP]) * sp; in.headR = -clamp1(v[IN_HEADR]) * sr;
    // the dome follows a remote while it sends, the keyboard while a head key is off centre (then it anneals back)
    in.headHeld = remote != 0 || v[IN_HEADP] != 0 || v[IN_HEADR] != 0;
    st.domeH = -clamp1(v[IN_HEADH]) * 180;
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
    const BB8Sim& d = I(s)->sim;
    o->t = d.t; o->x = d.wX; o->z = d.wZ; o->yaw = d.psi; o->speed = d.pqd[0];
    // as the browser simulation sends it
    o->telSpeed = d.encSpeedFilt / 1000; o->telPitch = d.pitchDeg(); o->telRoll = d.leanDeg(); o->telHeading = wrap360(d.psi * R2D);
    o->telMode = d.driveState;
    o->mass = d.p.ms + d.p.mp + d.p.mh;
    o->contactRadius = d.p.R;
    o->modelHeight = 0;   // the BB-8 model's origin is on the ground
}
void readChannels(BBSimInstance* s, double* out) {
    const Instance& in = *I(s);
    for(int i = 0; i < NUM_CHANNELS; i++) out[i] = CHANNELS[i].get(in);
}

int readout(BBSimInstance* s, int i, const char** label, char* b, int n) {
    const BB8Sim& d = I(s)->sim;
    switch(i) {
    case 0: *label = "Mode"; snprintf(b, n, "%s", bb8sim::stateName(d.driveState)); return 1;
    case 1: *label = "Speed over ground"; snprintf(b, n, "%.0f mm/s", d.pqd[0] * 1000); return 1;
    case 2: *label = "Setpoint / commanded"; snprintf(b, n, "%.0f / %.0f mm/s", d.bal.offset, d.speedSP); return 1;
    case 3: *label = "Pitch (IMU)"; snprintf(b, n, "%.1f deg", d.pitchDeg()); return 1;
    case 4: *label = "Lean / roll goal"; snprintf(b, n, "%.1f / %.1f deg", d.leanDeg(), d.roll.goal); return 1;
    case 5: *label = "Roll servo load"; snprintf(b, n, "%.0f %% (peak %.0f %%)", d.rollLoad * 100, d.rollLoadPeak * 100); return 1;
    case 6: *label = "Dome pitch / roll"; snprintf(b, n, "%.1f / %.1f deg", d.headPitchDeg(), d.headRollDeg()); return 1;
    case 7: *label = "Dome magnets"; snprintf(b, n, "%.0f %% of hold (peak %.0f %%)", d.shearUse * 100, d.shearPeak * 100); return 1;
    case 8: *label = "PWM"; snprintf(b, n, "%.0f", d.pwm); return 1;
    case 9: *label = "Yaw rate"; snprintf(b, n, "%.0f deg/s", d.psiDot * R2D); return 1;
    case 10: *label = "Autotune"; snprintf(b, n, "%s", I(s)->tune.status.c_str()); return 1;
    case 11: *label = "  last"; snprintf(b, n, "%s", I(s)->tune.last.empty() ? "-" : I(s)->tune.last.c_str()); return 1;
    case 12: *label = "  result"; snprintf(b, n, "%s", I(s)->tune.result.empty() ? "-" : I(s)->tune.result.c_str()); return 1;
    }
    return 0;
}

const BBSimPlotSeries* plot() {
    static BBSimPlotSeries p[3] = {
        {"setpoint", channelIndex("drive", "vel_setpoint"), 1000},
        {"commanded", channelIndex("drive", "vel_cmd"), 1000},
        {"over ground", channelIndex("base", "speed"), 1000},
    };
    return p;
}

} // namespace

extern "C" BBSIM_EXPORT const BBSimPlugin* bbsim_plugin(void) {
    static BBSimPlugin p;
    if(p.apiVersion == 0) {
        p.apiVersion = BBSIM_API_VERSION;
        p.id = "bb8";
        p.title = "BB-8";
        p.defaultName = "BB8Sim";
        p.modelName = "BB8";
        p.droidType = 3;   // DROID_TYPE_BALANCING_2AXIS
        p.keyHelp = "W/S drive, A/D lean (turns while driving);\narrows dome pitch / roll, Q/E dome rotation";
        p.numInputs = NUM_INPUTS; p.inputs = INPUTS;
        p.numParams = (int)paramInfo().size(); p.params = paramInfo().data();
        p.numChannels = NUM_CHANNELS; p.channels = channelInfo().data();
        p.numPlot = 3; p.plot = plot(); p.plotTitle = "Speed, last 10 s"; p.plotUnit = "mm/s"; p.plotRange = 1000;
        p.numReadouts = 10;
        p.cameraDistance = 2.6;
        p.create = create; p.destroy = destroy; p.reset = reset;
        p.get_param = getParam; p.set_param = setParam;
        p.set_inputs = setInputs; p.set_drive_on = setDriveOn; p.set_terrain = setTerrain;
        p.advance = advance; p.get_state = getState; p.read_channels = readChannels; p.readout = readout;
    }
    return &p;
}
