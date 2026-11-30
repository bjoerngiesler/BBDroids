#include "SimParams.h"
#include "SimLink.h"
#include <LibBBRemotes.h>

#include <cstdio>
#include <cstring>
#include <map>

using namespace bb::rmt;

namespace simparams {

// Firmware parameters the simulation doesn't model: kept only so the parameter list matches the droid
static struct {
    float neckOffset = 0, headRollRange = 45, headRollOffset = 0, headPitchRange = 45, headPitchOffset = 0;
    float headHeadingRange = 90, headHeadingOffset = 0, aerialOffset = 0, aerialAnim = -45;
    float faAerialSpeedSP = 0.05f, faHeadAnnealTime = 0.5f;
} notSimulated;

static std::map<std::string, double> defaults;   // "group.name" -> firmware default, for resetDroidParameters()

static bool writeParams(const std::string& key, const void* data, size_t size) {
    FILE* f = fopen(("params_" + key + ".par").c_str(), "wb");
    if(f == nullptr) return false;
    bool ok = fwrite(data, 1, size, f) == size;
    fclose(f);
    return ok;
}

static int readParams(const std::string& key, void* data, size_t maxSize) {
    FILE* f = fopen(("params_" + key + ".par").c_str(), "rb");
    if(f == nullptr) return -1;
    int n = (int)fread(data, 1, maxSize, f);
    fclose(f);
    return n;
}

void registerDroidParameters(SimLink& link) {
    ParameterRegistry& reg = ParameterRegistry::global();
    // a simulated firmware parameter: a member of dosim::Params
    auto sim = [&](ParameterGroup& g, const char* name, double dosim::Params::* f, double lo, double hi, double step, const std::string& help) {
        g.addFloat(name, [&link, f] { return (float)link.param(f); }, [&link, f](float v) { link.setParam(f, v); })
         .range(lo, hi).step(step).help(help);
    };
    auto other = [&](ParameterGroup& g, const char* name, float& var, double lo, double hi, double step, const std::string& help) {
        g.add(name, var).range(lo, hi).step(step).help(help + " (not simulated)");
    };
    using P = dosim::Params;

    ParameterGroup& drive = reg.group("drive");
    sim(drive, "max_speed", &P::maxSpeed, 100, 2000, 10, "Maximum speed in mm/s (only honored in speed control mode)");
    sim(drive, "accel", &P::accel, 100, 8000, 50, "Acceleration in mm/s^2 (setpoint ramp)");
    sim(drive, "speed_axis_gain", &P::speedAxisGain, 0, 2, 0.05, "Gain for controller speed axis");
    sim(drive, "rot_axis_gain", &P::rotAxisGain, 0, 2, 0.05, "Gain for controller rot axis");
    sim(drive, "mot_deadband", &P::motorDeadband, 0, 40, 1, "Deadband for drive motors (PWM)");
    sim(drive, "lean_head_to_body", &P::leanHeadToBody, -1, 1, 0.05, "Lean multiplier to counter head motion with body motion");
    drive.addBool("auto_pos_control", [&link] { return link.driveModeSetting() == dosim::SET_AUTOPOS; },
                  [&link](bool on) {
                      if(on) link.setDriveMode(dosim::SET_AUTOPOS);
                      else if(link.driveModeSetting() == dosim::SET_AUTOPOS) link.setDriveMode(dosim::SET_VEL);
                  }).help("Automatically switch to position control when the stick is idle");

    ParameterGroup& pid = reg.group("pid");
    sim(pid, "wheel_kp", &P::wheelKp, 0, 0.5, 0.005, "Proportional constant for wheel speed PID controller");
    sim(pid, "wheel_ki", &P::wheelKi, 0, 3, 0.01, "Integrative constant for wheel speed PID controller");
    sim(pid, "wheel_kd", &P::wheelKd, 0, 0.1, 0.001, "Derivative constant for wheel speed PID controller");
    sim(pid, "bal_kp", &P::balKp, 0, 60, 0.5, "Proportional constant for balance PID controller");
    sim(pid, "bal_ki", &P::balKi, 0, 30, 0.5, "Integrative constant for balance PID controller");
    sim(pid, "bal_kd", &P::balKd, 0, 5, 0.05, "Derivative constant for balance PID controller");
    sim(pid, "auto_pos_kp", &P::autoPosKp, 0, 20, 0.1, "Proportional constant for auto position PID controller");
    sim(pid, "auto_pos_ki", &P::autoPosKi, 0, 5, 0.05, "Integrative constant for auto position PID controller");
    sim(pid, "auto_pos_kd", &P::autoPosKd, 0, 2, 0.01, "Derivative constant for auto position PID controller");
    sim(pid, "pos_kp", &P::posKp, 0, 10, 0.05, "Proportional constant for position PID controller (DRIVE_POS)");
    sim(pid, "pos_ki", &P::posKi, 0, 5, 0.05, "Integrative constant for position PID controller (DRIVE_POS)");
    sim(pid, "pos_kd", &P::posKd, 0, 2, 0.01, "Derivative constant for position PID controller (DRIVE_POS)");

    ParameterGroup& head = reg.group("head");
    sim(head, "neck_range", &P::neckRange, 5, 90, 1, "Neck servo movement range (degrees)");
    other(head, "neck_offset", notSimulated.neckOffset, -45, 45, 0.5, "Neck servo offset");
    other(head, "head_roll_range", notSimulated.headRollRange, 0, 180, 1, "Head roll servo movement range");
    other(head, "head_roll_offset", notSimulated.headRollOffset, -45, 45, 0.5, "Head roll servo offset");
    other(head, "head_pitch_range", notSimulated.headPitchRange, 0, 180, 1, "Head pitch servo movement range");
    other(head, "head_pitch_offset", notSimulated.headPitchOffset, -45, 45, 0.5, "Head pitch servo offset");
    other(head, "heading_range", notSimulated.headHeadingRange, 0, 180, 1, "Head heading servo movement range (firmware: head_heading_range)");
    other(head, "heading_offset", notSimulated.headHeadingOffset, -45, 45, 0.5, "Head heading servo offset (firmware: head_heading_offset)");
    other(head, "aerial_offset", notSimulated.aerialOffset, -90, 90, 1, "Offset for aerials");
    other(head, "aerial_anim", notSimulated.aerialAnim, -90, 90, 1, "Animation angle for aerials");

    ParameterGroup& fa = reg.group("fa");
    sim(fa, "fa_neck_imu_pitch", &P::faNeckIMUPitch, -2, 2, 0.05, "Free Anim - neck on IMU pitch");
    sim(fa, "fa_neck_imu_accel", &P::faNeckIMUAccel, -0.05, 0.05, 0.001, "Free Anim - neck on IMU accel (not simulated: no acceleration in the model)");
    sim(fa, "fa_neck_sp_accel", &P::faNeckSPAccel, -0.05, 0.05, 0.001, "Free Anim - neck on accel setpoint");
    sim(fa, "fa_neck_speed", &P::faNeckSpeed, -0.1, 0.1, 0.001, "Free Anim - neck on wheel speed");
    sim(fa, "fa_neck_speed_sp", &P::faNeckSpeedSP, -0.1, 0.1, 0.001, "Free Anim - neck on wheel speed setpoint");
    sim(fa, "fa_head_pitch_sp", &P::faHeadPitchSpeedSP, -0.05, 0.05, 0.001, "Free Anim - head pitch on wheel speed setpoint (firmware: fa_head_pitch_speed_sp)");
    sim(fa, "fa_head_roll_turn", &P::faHeadRollTurn, -0.5, 0.5, 0.01, "Free Anim - head roll on turn speed");
    sim(fa, "fa_heading_turn", &P::faHeadHeadingTurn, -0.5, 0.5, 0.01, "Free Anim - head heading on turn speed (firmware: fa_head_heading_turn)");
    other(fa, "fa_aerial_speed", notSimulated.faAerialSpeedSP, -0.5, 0.5, 0.01, "Free Anim - aerial position on wheel speed setpoint");
    other(fa, "fa_anneal_time", notSimulated.faHeadAnnealTime, 0, 5, 0.05, "Free Anim - head anneal time (firmware: fa_head_anneal_time)");

    // the firmware defaults, before saved values are loaded
    for(uint8_t gi = 0; gi < reg.numGroups(); gi++) {
        ParameterGroup* g = reg.groupAt(gi);
        for(uint8_t pi = 0; pi < g->numParameters(); pi++) {
            Parameter* p = g->parameterAt(pi);
            defaults[g->name() + "." + p->name()] = Parameter::toDouble(p->type(), p->value());
        }
    }
    reg.setStorageFunctions(readParams, writeParams);
    reg.load();
}

void resetDroidParameters() {
    ParameterRegistry& reg = ParameterRegistry::global();
    for(uint8_t gi = 0; gi < reg.numGroups(); gi++) {
        ParameterGroup* g = reg.groupAt(gi);
        for(uint8_t pi = 0; pi < g->numParameters(); pi++) {
            Parameter* p = g->parameterAt(pi);
            auto it = defaults.find(g->name() + "." + p->name());
            if(it != defaults.end()) p->set(it->second);
        }
    }
}

bool saveDroidParameters() { return ParameterRegistry::global().save(); }

// ---- physics (private to the simulator)
using P = dosim::Params;
const PhysicsDef PHYSICS[] = {
    {"crr", "Rolling resistance, constant (x weight)", 0, 0.15, 0.005, "", &P::crr, nullptr, "Ground"},
    {"cRoll", "Rolling resistance, viscous", 0, 15, 0.1, "N/(m/s)", &P::cRoll, nullptr, "Ground"},
    {"mc", "Chassis mass incl. lead", 1, 8, 0.05, "kg", &P::mc, nullptr, "Masses"},
    {"lc", "Chassis CoM below axle", 0, 0.12, 0.001, "m", &P::lc, nullptr, "Masses"},
    {"mHead", "Head assembly mass", 0, 3, 0.05, "kg", &P::mHead, nullptr, "Masses"},
    {"headMoment", "Head unbalance (+ = top-heavy)", -0.2, 0.3, 0.005, "kg m", &P::headMoment, nullptr, "Masses"},
    {"headInertia", "Head inertia about axle", 0.005, 0.3, 0.005, "kg m2", &P::headInertia, nullptr, "Masses"},
    {"mw", "Wheel halves mass", 0.1, 2, 0.05, "kg", &P::mw, nullptr, "Masses"},
    {"r", "Wheel radius", 0.09, 0.15, 0.001, "m", &P::r, nullptr, "Mechanics"},
    {"b", "Track width", 0.05, 0.2, 0.001, "m", &P::b, nullptr, "Mechanics"},
    {"wheelK", "Wheel inertia factor (1 = ring)", 0.3, 1, 0.05, "", &P::wheelK, nullptr, "Mechanics"},
    {"Ic", "Chassis inertia about its CoM", 0.001, 0.05, 0.001, "kg m2", &P::Ic, nullptr, "Mechanics"},
    {"Iz", "Yaw inertia", 0.005, 0.1, 0.001, "kg m2", &P::Iz, nullptr, "Mechanics"},

    {"cYaw", "Yaw scrub friction", 0, 0.5, 0.005, "Nm/(rad/s)", &P::cYaw, nullptr, "Mechanics"},
    {"bBear", "Bearing friction per side", 0, 0.1, 0.001, "Nm/(rad/s)", &P::bBear, nullptr, "Mechanics"},
    {"turning", "Yaw dynamics", 0, 0, 0, "", nullptr, &P::turning, "Mechanics"},
    {"tauStall", "Motor stall torque per side at wheel", 0.5, 6, 0.1, "Nm", &P::tauStall, nullptr, "Motors and servo"},
    {"vNoLoad", "Motor no-load speed at PWM 255", 500, 3000, 50, "mm/s", &P::vNoLoad, nullptr, "Motors and servo"},
    {"servoStall", "Neck servo stall torque", 0.3, 5, 0.1, "Nm", &P::servoStall, nullptr, "Motors and servo"},
    {"servoNoLoad", "Neck servo no-load speed", 10, 120, 1, "rpm", &P::servoNoLoad, nullptr, "Motors and servo"},
    {"neckGear", "Neck gear (servo deg per neck deg)", 1, 3, 0.01, "", &P::neckGear, nullptr, "Motors and servo"},
    {"servoF", "Servo position loop bandwidth", 0.5, 15, 0.1, "Hz", &P::servoF, nullptr, "Motors and servo"},
    {"servoZeta", "Servo position loop damping", 0.1, 2, 0.05, "", &P::servoZeta, nullptr, "Motors and servo"},
    {"headServoSpeed", "Head servo speed (0 = no servo model)", 0, 1000, 10, "deg/s", &P::headServoSpeed, nullptr, "Motors and servo"},
    {"headServoF", "Head servo bandwidth", 0.5, 20, 0.5, "Hz", &P::headServoF, nullptr, "Motors and servo"},
    {"imuPitchSign", "IMU pitch sign (+1 = nose down positive)", -1, 1, 2, "", &P::imuPitchSign, nullptr, "Sensors"},
    {"neckServoSign", "Neck servo sign (+1 = positive is backward)", -1, 1, 2, "", &P::neckServoSign, nullptr, "Sensors"},
    {"pitchAtRest", "Pitch at rest (calibration)", -10, 10, 0.1, "deg", &P::pitchAtRest, nullptr, "Sensors"},
    {"encoderQuantize", "Encoder quantisation", 0, 0, 0, "", nullptr, &P::encoderQuantize, "Sensors"},
    {"wheelIBound", "Wheel PID I bound (firmware 255)", 0, 2000, 5, "mm", &P::wheelIBound, nullptr, "Firmware constants"},
    {"balErrDeadband", "Balance error deadband (firmware 1)", 0, 3, 0.1, "deg", &P::balErrDeadband, nullptr, "Firmware constants"},
    {"posStickRange", "DRIVE_POS offset at full stick (firmware 1000)", 100, 3000, 50, "mm", &P::posStickRange, nullptr, "Firmware constants"},
};
const int NUM_PHYSICS = sizeof(PHYSICS) / sizeof(PHYSICS[0]);

bool loadPhysics(SimLink& link, const std::string& path) {
    FILE* f = fopen(path.c_str(), "r");
    if(f == nullptr) return false;
    char line[256];
    while(fgets(line, sizeof line, f)) {
        char key[64];
        double v;
        if(sscanf(line, "%63[^=]=%lf", key, &v) != 2) continue;
        for(int i = 0; i < NUM_PHYSICS; i++) {
            if(strcmp(PHYSICS[i].key, key) != 0) continue;
            if(PHYSICS[i].field) link.setParam(PHYSICS[i].field, v);
            else link.setBoolParam(PHYSICS[i].boolField, v != 0);
        }
    }
    fclose(f);
    return true;
}

bool savePhysics(SimLink& link, const std::string& path) {
    FILE* f = fopen(path.c_str(), "w");
    if(f == nullptr) return false;
    fprintf(f, "# BBRemotes Simulator: physics of the simulated D-O (key=value)\n");
    for(int i = 0; i < NUM_PHYSICS; i++) {
        const PhysicsDef& d = PHYSICS[i];
        if(d.field) fprintf(f, "%s=%.6g\n", d.key, link.param(d.field));
        else fprintf(f, "%s=%d\n", d.key, link.boolParam(d.boolField) ? 1 : 0);
    }
    return fclose(f) == 0;
}

void resetPhysics(SimLink& link) {
    dosim::Params def;
    for(int i = 0; i < NUM_PHYSICS; i++) {
        const PhysicsDef& d = PHYSICS[i];
        if(d.field) link.setParam(d.field, def.*d.field);
        else link.setBoolParam(d.boolField, def.*d.boolField);
    }
}

} // namespace simparams
