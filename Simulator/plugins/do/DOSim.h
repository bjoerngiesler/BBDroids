// DOSim: simulation of the D-O drive -- a 1:1 port of the browser simulation's core (reference/dosim.js, from
// BBDroids Attic/DODroid/sim). Keep both in step: `make check` runs the same scripted inputs through both and
// compares the results.
//
//  - Planar pitch model, 3 DOF:
//      x   : wheel centre position over ground (rolling without slip)
//      th  : chassis absolute angle (chassis CoM below the axle; + = CoM swings forward)
//      phi : neck absolute angle (neck + head above the axle; + = forward)
//  - Yaw from the left/right wheel torque difference (1 DOF)
//  - Firmware control from DODroid / LibBB reproduced (100 Hz loop, head and drive alternate -> 50 Hz each)
//  - Ground: flat, or the obstacle course (set `terrain`): the slope along the heading at the wheel contact
#pragma once

#include <cmath>
#include <deque>
#include <string>
#include "Terrain.h"

namespace dosim {

constexpr double D2R = M_PI / 180, R2D = 180 / M_PI, G = 9.81;

//! LibBB LowPassFilter (bilinear Butterworth 2nd order, no prewarping)
class LowPassFilter {
public:
    LowPassFilter(double cutoff, double sampleFreq): cutoff_(cutoff), dt_(1 / sampleFreq) { reset(); calc(); }
    double filter(double xn);
    void reset() { x_[0] = x_[1] = x_[2] = y_[0] = y_[1] = y_[2] = 0; }
private:
    void calc();
    double cutoff_, dt_, b0_ = 0, b1_ = 0, b2_ = 0, a0_ = 0, a1_ = 0;
    double x_[3], y_[3];
};

//! LibBB PIDController (the paths DODroid uses)
class PID {
public:
    double kp = 0, ki = 0, kd = 0, goal = 0, offset = 0;
    bool reverse = false;
    double gain = 1;          // input_.controlGain() in LibBB, multiplies the control term (encoder in mm: 1/mmPerTick)
    bool iBounded = false;
    double iMin = 0, iMax = 0, errDbMin = 0, errDbMax = 0;
    void reset() { lastErr_ = errI_ = lastErrD_ = lastControl_ = 0; dFilter_.reset(); }
    void setIBounds(double a, double b) { iBounded = true; iMin = a; iMax = b; }
    double update(double present, double dt);
private:
    double lastErr_ = 0, errI_ = 0, lastErrD_ = 0, lastControl_ = 0;
    LowPassFilter dFilter_{5.0, 100};
};

enum DriveMode { VEL = 0, AUTO_POS = 1, OFF = 2, POS = 3 };

//! Floors (from the BB-8 simulation; values for D-O's smaller wheels, which sink into carpet more -- estimates)
struct Ground { const char* label; double crr, cRoll; };
static const Ground GROUNDS[] = {
    {"Smooth hard floor", 0, 2.0},
    {"Low-pile office carpet", 0.03, 4.0},
    {"Medium-pile living-room carpet", 0.06, 7.0},
};
static const int NUM_GROUNDS = sizeof(GROUNDS) / sizeof(GROUNDS[0]);
const char* modeName(int mode);
//! The drive mode setting: DRIVE_VEL, DRIVE_POS (stick = position offset), or DRIVE_VEL with input and
//! DRIVE_AUTO_POS after 500 ms idle (firmware default, auto_pos_control true)
enum ModeSetting { SET_VEL, SET_POS, SET_AUTOPOS };

struct Params {
    // Geometry and masses, derived from the CAD (JamesB D-OEvo V3) where noted
    double r = 0.1155;         // m   wheel radius (the builder's CAD tyre, confirmed 2026-12-02; the older CAD's TPU rim
                               //     was 252.6 mm, NewDODroid's WHEEL_CIRCUMFERENCE gives 0.115)
    double b = 0.100;          // m   track width (CAD: wheel halves 100 mm apart; firmware WHEEL_DISTANCE 95)
    double mw = 0.45;          // kg  both wheel halves incl. tyres
    double wheelK = 0.75;      //     wheel inertia = wheelK * mw * r^2 (ring-like)
    double mc = 3.9;           // kg  chassis incl. batteries and lead
    double lc = 0.057;         // m   chassis CoM below the axle
    double Ic = 0.012;         // kg m^2 chassis inertia about its own CoM (estimate)
    double mHead = 1.2;        // kg  head assembly incl. its counterweight (estimate)
    double headMoment = 0.0;   // kg m  net m*d about the axle (+ = top-heavy)
    double headInertia = 0.022;// kg m^2 about the axle
    double Ln = 0.19;          // m   axle to head pivot (drawing only)
    double neckGear = 1.69;    //     neck servo degrees per degree of neck motion (assumption)
    double Iz = 0.02;          // kg m^2 yaw inertia (estimate)
    double cRoll = 2.0;        // N/(m/s) rolling resistance, viscous part (estimate)
    double crr = 0;            //     rolling resistance coefficient: constant part crr * weight, 0 = smooth floor (see GROUNDS)
    double cYaw = 0.05;        // Nm/(rad/s) yaw scrub friction (estimate)
    double bBear = 0.01;       // Nm/(rad/s) bearing friction per side (estimate)
    // Drive motors (per side, at the wheel): Pololu 25D 20.4:1 @ 4S, 97/18 to the wheel
    double tauStall = 2.3;     // Nm  per side at the wheel
    double vNoLoad = 1500;     // mm/s at PWM 255
    double motorStiction = 0;  // Nm per side at the wheel: static (Coulomb) friction of motor and gears, 0 = none
    // In the station (2026-12-22, for the autotune): the body is held upright, the wheels turn freely on its
    // rollers -- only the wheels' own inertia, the bearings and the rollers' drag.
    bool station = false;
    double stationDrag = 0.004; // Nm/(rad/s) per side, the station's rollers (estimate)
    // Neck servo XL430-W250 @ 12 V
    double servoStall = 1.5, servoNoLoad = 61, servoF = 4.0, servoZeta = 0.8;
    // Head servos (pitch, heading, roll): not in the browser simulation, which shows the firmware's head goals
    // directly. Each follows its goal with this bandwidth, limited to this speed. 0 = no servo model.
    double headServoSpeed = 300;  // deg/s
    double headServoF = 5;        // Hz
    double pitchAtRest = 0;    // deg, IMU pitch measured at rest during calibration
    double imuPitchSign = 1;   // +1: IMU pitch positive = chassis top forward (nose down)
    double neckServoSign = 1;  // +1: positive neck servo angle = neck backward
    bool encoderQuantize = true;
    // Firmware parameters (DOParams)
    double neckRange = 45, motorDeadband = 10;
    double wheelKp = 0.06, wheelKi = 0.8, wheelKd = 0, wheelIBound = 255;
    double balKp = 20, balKi = 0, balKd = 0, balErrDeadband = 1.0;
    double autoPosKp = 6, autoPosKi = 0.2, autoPosKd = 0;
    double posKp = 1.2, posKi = 0.2, posKd = 0;   // DRIVE_POS (secondary remote), firmware defaults
    double posStickRange = 1000;  // mm position offset at full stick in DRIVE_POS
    ModeSetting driveMode = SET_AUTOPOS;
    double maxSpeed = 1000, accel = 2500;
    // From the simulator into the firmware (2026-12-26): Drive.jerk, Balance.ff_accel, Balance.ff_speed,
    // Position.auto_at_rest, computed the same way. 0 / false = off, the firmware's defaults.
    double jerk = 0;           // mm/s^3, limits how fast the speed ramp's acceleration changes (S-curve)
    double ffAccel = 0;        // deg of IMU pitch per m/s^2 of ramp acceleration, added to the balance goal
    double ffSpeed = 0;        // deg of IMU pitch per m/s of ramp speed, added to the balance goal
    bool autoPosAtRest = false; // auto position only once the ramp is done and the droid (nearly) stands, and the
                                // switch between velocity and auto position resets only the position controller
    double speedAxisGain = 1.0, rotAxisGain = 0.4;
    double leanHeadToBody = 0.0;
    double faNeckIMUAccel = 0, faNeckIMUPitch = 0.7, faNeckSPAccel = -0.005, faNeckSpeed = -0.01, faNeckSpeedSP = -0.04;
    double faHeadPitchSpeedSP = -0.01, faHeadRollTurn = 0.10, faHeadHeadingTurn = 0.14;
    double headPitchRange = 45, headRollRange = 45, headHeadingRange = 90;   // servo degrees around 180 (firmware setRange())
    // Experiment, not in the firmware (false = firmware): the head inputs and free animation are a "look" goal --
    // heading first, then a nod about the head's own sideways axis, then a roll about its line of sight, on top of the
    // neck compensation -- solved into D-O's pitch / heading / roll chain. Without it the remote drives the joints, so
    // with the head turned aside the pitch servo tilts the head about the droid's axis, not the head's.
    bool headLook = false;
    double headLookFade = 70;   // deg heading from which the look nod / roll fade out towards 90
    bool turning = true;
};

//! What the remote (or keyboard) commands. vel, rot, lean in [-1, 1]; head angles in degrees.
struct Input {
    double vel = 0, rot = 0, headP = 0, headH = 0, headR = 0, lean = 0;
    bool driveOn = true;
};

//! One log sample (every drive step, 50 Hz), as the browser version's plots use them
struct Sample {
    double t, vSP, vCmd, vGround, vEnc, pitch, neckRel, neckAbs, pwmL, pwmR, rotSP, yawRate;
};

class DOSim {
public:
    explicit DOSim(const Params& p = Params()) : p(p) { reset(); }
    void reset();
    void applyParams();
    //! Advances by dt seconds (in 1 ms physics steps; the firmware runs every 10 ms).
    void advance(double dt);

    Params p;
    Input input;
    //! Direct motor commands (the autotune's open-loop and relay tests), bypassing the drive controllers
    bool pwmOverride = false;
    double pwmOverL = 0, pwmOverR = 0;
    const simcore::Terrain* terrain = nullptr;   //!< the ground (e.g. the obstacle course), or nullptr: flat
    double betaP = 0;                  //!< slope along the heading at the contact point (rad, + = rising ahead)

    // State (see the header comment)
    double t = 0;
    double q[3] = {0, 0, 0}, qd[3] = {0, 0, 0};   // x, th, phi and their rates
    double psi = 0, psiDot = 0;                    // yaw (+ = to the right) and its rate
    double wX = 0, wZ = 0;                         // position on the ground: x forward at start, z to the right
    double distL = 0, distR = 0;                   // distance each wheel rolled
    std::deque<std::pair<double, double>> trail;   // (wX, wZ) every 50 ms, up to 1200 points

    // Firmware state
    int mode = VEL;
    double goalVel = 0, goalRot = 0, curVel = 0, curAcc = 0, curRot = 0, pwmL = 0, pwmR = 0, balOut = 0;
    double neckGoal = 0, headPitch = 0, headHeading = 0, headRoll = 0;   // firmware goals (degrees)
    double headPitchAct = 0, headHeadingAct = 0, headRollAct = 0;         // where the head servos are
    double headLookShare = 1;   // headLook: share of the look nod and roll the servo ranges allow (1 = all)
    std::deque<Sample> log;                        // up to 1000 samples (20 s)

    double pitchDeg() const { return -p.imuPitchSign * (q[1] + betaP) * R2D; }   // relative to true vertical (slopes)
    double neckAbsDeg() const { return (q[2] - betaP) * R2D; }
    double neckRel() const { return q[2] + q[1]; }
    double lateralAccel() const { return qd[0] * psiDot; }
    double lateralLimit() const;
    double cogAboveAxle() const;
    //! Wheel angles and rates relative to the chassis (what the encoders measure), rad and rad/s, + = rolling forward
    double wheelAngleL() const { return relAngL_; }
    double wheelAngleR() const { return relAngR_; }
    double wheelRateL() const { return wheelRelL(); }
    double wheelRateR() const { return wheelRelR(); }
    double balanceOutput() const { return balOut; }
    //! What the firmware's encoders and IMU report (filtered encoder speed mm/s, position mm; IMU pitch rate deg/s)
    double encSpeedL() const { return encL_.filt; }
    double encSpeedR() const { return encR_.filt; }
    double encPosL() const { return encL_.posMM; }
    double encPosR() const { return encR_.posMM; }
    double pitchRateDeg() const { return -p.imuPitchSign * qd[1] * R2D; }

private:
    struct Encoder { double ticks = 0, speed = 0, filt = 0, posMM = 0; LowPassFilter f{25, 100}; };
    int wantedMode() const { return p.driveMode == SET_POS ? POS : VEL; }
    void switchDrive(int m);
    void switchAutoPos(int m);
    void solveHeadLook(double base, double heading, double nod, double roll);   // VEL <-> AUTO_POS, as set by autoPosAtRest
    void controlTick(double dt);
    void stepDrive(double dt, double pitch);
    void stepHead(double pitch, double yawRate);
    double motorTorque(double pwm, double wRel) const;
    void deriv(const double s[7], double out[7]);
    double wheelRelL() const { return (qd[0] + psiDot * p.b / 2) / p.r + qd[1]; }
    double wheelRelR() const { return (qd[0] - psiDot * p.b / 2) / p.r + qd[1]; }
    void logSample();

    PID lPID_, rPID_, bal_, pos_;
    LowPassFilter balF_{100, 100};
    Encoder encL_, encR_;
    double relAngL_ = 0, relAngR_ = 0;
    double stWL_ = 0, stWR_ = 0;   // wheel rates in the station (rad/s)
    int seq_ = 0, modeKey_ = SET_AUTOPOS;
    bool betaReady_ = false;
    double msNoInput_ = 0, posZero_ = 0, neckTarget_ = 0, lean_ = 0, ctrlAcc_ = 0, trailAcc_ = 0;
};

} // namespace dosim
