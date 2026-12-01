#include "SimTelemetry.h"
#include "SimLink.h"
#include <LibBBRemotes.h>
#include <cmath>

using namespace bb::rmt;
using dosim::DOSim;
using dosim::D2R;

static double wrapPi(double a) { a = fmod(a + M_PI, 2 * M_PI); return a < 0 ? a + M_PI : a - M_PI; }

void simtelemetry::registerChannels(SimLink& link) {
    TelemetryRegistry& reg = TelemetryRegistry::global();
    auto ch = [&link](TelemetryGroup& g, const char* name, TelemetryUnit unit, float scale, double (*f)(const DOSim&)) {
        g.add(name, unit, scale, [&link, f] { return float(link.read(f)); });
    };
    // Base: where the droid is and where it heads (odometry over ground, from the start)
    TelemetryGroup& base = reg.group("base");
    ch(base, "x", TELEM_UNIT_M, 0.01f, [](const DOSim& s) { return s.wX; });
    ch(base, "y", TELEM_UNIT_M, 0.01f, [](const DOSim& s) { return -s.wZ; });
    ch(base, "yaw", TELEM_UNIT_RAD, 0.001f, [](const DOSim& s) { return wrapPi(-s.psi); });
    ch(base, "speed", TELEM_UNIT_M_S, 0.001f, [](const DOSim& s) { return s.qd[0]; });
    ch(base, "yaw_rate", TELEM_UNIT_RAD_S, 0.001f, [](const DOSim& s) { return -s.psiDot; });
    ch(base, "roll", TELEM_UNIT_RAD, 0.001f, [](const DOSim&) { return 0.0; });
    // Body: chassis (= IMU) pitch, + = nose down; neck relative to the chassis, + = forward
    TelemetryGroup& body = reg.group("body");
    ch(body, "pitch", TELEM_UNIT_RAD, 0.001f, [](const DOSim& s) { return s.pitchDeg() * D2R; });
    ch(body, "pitch_rate", TELEM_UNIT_RAD_S, 0.001f, [](const DOSim& s) { return -s.qd[1]; });
    ch(body, "neck_rel", TELEM_UNIT_RAD, 0.001f, [](const DOSim& s) { return s.neckRel(); });
    ch(body, "neck_servo", TELEM_UNIT_DEG, 0.01f, [](const DOSim& s) { return s.neckGoal; });
    // Drive: wheels relative to the chassis (encoders), motor commands, speed setpoints
    TelemetryGroup& drive = reg.group("drive");
    ch(drive, "wheelL_ang", TELEM_UNIT_RAD, 0.001f, [](const DOSim& s) { return wrapPi(s.wheelAngleL()); });
    ch(drive, "wheelR_ang", TELEM_UNIT_RAD, 0.001f, [](const DOSim& s) { return wrapPi(s.wheelAngleR()); });
    ch(drive, "wheelL_vel", TELEM_UNIT_RAD_S, 0.001f, [](const DOSim& s) { return s.wheelRateL(); });
    ch(drive, "wheelR_vel", TELEM_UNIT_RAD_S, 0.001f, [](const DOSim& s) { return s.wheelRateR(); });
    ch(drive, "pwmL", TELEM_UNIT_PWM, 1.0f, [](const DOSim& s) { return s.pwmL; });
    ch(drive, "pwmR", TELEM_UNIT_PWM, 1.0f, [](const DOSim& s) { return s.pwmR; });
    ch(drive, "vel_setpoint", TELEM_UNIT_M_S, 0.001f, [](const DOSim& s) { return s.goalVel / 1000; });
    ch(drive, "vel_ramped", TELEM_UNIT_M_S, 0.001f, [](const DOSim& s) { return s.curVel / 1000; });
    // Head: the servos (actual), + = counter-clockwise about the axis (pitch + = nose down). A positive servo
    // angle (firmware degrees) pitches the head nose up, but turns and rolls it counter-clockwise -- checked on
    // the real droid (2026-12-01).
    TelemetryGroup& head = reg.group("head");
    ch(head, "pitch", TELEM_UNIT_RAD, 0.001f, [](const DOSim& s) { return -s.headPitchAct * D2R; });
    ch(head, "heading", TELEM_UNIT_RAD, 0.001f, [](const DOSim& s) { return s.headHeadingAct * D2R; });
    ch(head, "roll", TELEM_UNIT_RAD, 0.001f, [](const DOSim& s) { return s.headRollAct * D2R; });
    ch(head, "pitch_goal", TELEM_UNIT_RAD, 0.001f, [](const DOSim& s) { return -s.headPitch * D2R; });
    ch(head, "heading_goal", TELEM_UNIT_RAD, 0.001f, [](const DOSim& s) { return s.headHeading * D2R; });
    ch(head, "roll_goal", TELEM_UNIT_RAD, 0.001f, [](const DOSim& s) { return s.headRoll * D2R; });
    // Controller internals
    TelemetryGroup& ctrl = reg.group("ctrl");
    ch(ctrl, "mode", TELEM_UNIT_NONE, 1.0f, [](const DOSim& s) { return double(s.mode); });
    ch(ctrl, "balance_out", TELEM_UNIT_MM_S, 0.1f, [](const DOSim& s) { return s.balanceOutput(); });
}
