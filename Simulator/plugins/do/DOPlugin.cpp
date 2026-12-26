// The D-O plugin (BBSimPlugin.h): DOSim with the inputs, default mixes and parameters of the D-O firmware
// (NewDODroid), and its telemetry channels in the convention of the D-O model (apps/models/DO/model.urdf) and
// ROS REP-103: x forward, y left, z up, angles counter-clockwise about the axis, radians, metres.
#include "DOSim.h"
#include "PluginSupport.h"

#include <algorithm>
#include <cstring>
#include <string>

using namespace simcore;
using dosim::DOSim;
using dosim::Params;
using dosim::D2R;
using dosim::R2D;

namespace {

// Firmware parameters the simulation doesn't model: kept only so the parameter list matches the droid
enum NotSim { NECK_OFFSET, HEAD_ROLL_RANGE, HEAD_ROLL_OFFSET, HEAD_PITCH_RANGE, HEAD_PITCH_OFFSET, HEADING_RANGE,
              HEADING_OFFSET, AERIAL_OFFSET, AERIAL_ANIM, FA_AERIAL_SPEED, FA_ANNEAL_TIME, NUM_NOTSIM };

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

struct Instance {
    DOSim sim;
    Head head;
    double notSim[NUM_NOTSIM] = {0, 45, 0, 45, 0, 90, 0, 0, -45, 0.05, 0.5};
    CallbackTerrain terrain;
    bool driveOn = true;
};

// ---- inputs: those of NewDODroid (DODroid.cpp), same order, default axis layout (BBRTypes.h); the secondary
// (right) remote's axes are + 19. As SimBridge (apps/SimBridge/src/SimBridgeCore.h).
#define I_CEN {-100, -50, 0, 50, 100}
#define I_POS {0, 25, 50, 75, 100}
const BBSimInput INPUTS[] = {
    {"turn", 0, I_CEN, 1, BBSIM_KEY_AD, 3},
    {"vel", 1, I_CEN, 1, BBSIM_KEY_WS, 3},
    {"headP", 2, I_CEN, 0, 0, 0},
    {"headR", 3, I_CEN, 0, 0, 0},
    {"headH", 4, I_CEN, 0, 0, 0},
    {"nod", 1 + 19, I_CEN, 0, BBSIM_KEY_QE, 2},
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
        notSim("head", "head_roll_range", HEAD_ROLL_RANGE, 0, 180, 1, "Head roll servo movement range"),
        notSim("head", "head_roll_offset", HEAD_ROLL_OFFSET, -45, 45, 0.5, "Head roll servo offset"),
        notSim("head", "head_pitch_range", HEAD_PITCH_RANGE, 0, 180, 1, "Head pitch servo movement range"),
        notSim("head", "head_pitch_offset", HEAD_PITCH_OFFSET, -45, 45, 0.5, "Head pitch servo offset"),
        notSim("head", "heading_range", HEADING_RANGE, 0, 180, 1, "Head heading servo movement range (firmware: head_heading_range)"),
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

void reset(BBSimInstance* s) {
    Instance& in = *I(s);
    in.sim.reset();
    in.sim.input.driveOn = in.driveOn;
}
double getParam(BBSimInstance* s, int i) { return i >= 0 && i < (int)params().size() ? params()[i].get(*I(s)) : 0; }
void setParam(BBSimInstance* s, int i, double v) { if(i >= 0 && i < (int)params().size()) params()[i].set(*I(s), v); }

// As the browser simulation with a remote: head angles unscaled, +-1 = +-180 degrees (the firmware's convention)
void setInputs(BBSimInstance* s, const double* v, int) {
    dosim::Input& in = I(s)->sim.input;
    in.vel = clamp1(v[IN_VEL]); in.rot = clamp1(v[IN_TURN]); in.lean = clamp1(v[IN_NOD]);
    in.headP = clamp1(v[IN_HEADP]) * 180; in.headH = clamp1(v[IN_HEADH]) * 180; in.headR = clamp1(v[IN_HEADR]) * 180;
}
void setDriveOn(BBSimInstance* s, int on) { I(s)->driveOn = on != 0; I(s)->sim.input.driveOn = on != 0; }
void setTerrain(BBSimInstance* s, BBSimGradientFn fn, void* ctx) {
    Instance& in = *I(s);
    in.terrain.fn = fn; in.terrain.ctx = ctx;
    in.sim.terrain = fn ? &in.terrain : nullptr;
}
void advance(BBSimInstance* s, double dt) { I(s)->sim.advance(dt); }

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
        p.keyHelp = "W/S drive, A/D turn, Q/E neck lean";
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
