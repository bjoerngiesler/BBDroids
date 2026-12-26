// BB8Sim: simulation of the BB-8 drive -- a 1:1 port of the browser simulation's core (reference/bb8sim.js, from
// BBDroids BB8Droid/sim/sim.js). Keep both in step: `make check` runs the same scripted inputs through
// both and compares the results (test/expected_bb8*.csv); BBDroids' sim/README.md explains the model.
//
//  - Two decoupled planar models (pitch plane x-z, roll plane y-z), 3 DOF each:
//      s  : position of the sphere centre over ground (rolling without slip)
//      a1 : absolute angle of the pendulum (point mass mp at distance l below the sphere centre)
//      a2 : absolute angle of the head (point mass mh at distance L above the sphere centre)
//  - Cornering: yaw rate from the axle lean, centrifugal force in the roll plane
//  - Servos as Dynamixel profiles plus a PD position loop limited by the torque-speed curve
//  - Firmware controllers from BB8Droid / LibBB replicated (100 Hz)
//  - Ground: a global incline, plus the obstacle course (set `terrain`)
#pragma once

#include "Terrain.h"
#include <cmath>
#include <vector>

namespace bb8sim {

constexpr double D2R = M_PI / 180, R2D = 180 / M_PI, G = 9.81;

//! LibBB LowPassFilter (bilinear, 2nd order Butterworth, no prewarping)
class LowPassFilter {
public:
    LowPassFilter(double cutoff = 1, double sampleFreq = 100): cutoff_(cutoff), dt_(1 / sampleFreq) { reset(); calc(); }
    void setCutoff(double c) { cutoff_ = c; calc(); }
    double filter(double xn);
    void reset() { x_[0] = x_[1] = x_[2] = y_[0] = y_[1] = y_[2] = 0; }
private:
    void calc();
    double cutoff_, dt_, b0_ = 0, b1c_ = 0, b2_ = 0, a0_ = 0, a1_ = 0;
    double x_[3], y_[3];
};

//! LibBB PIDController (only the code paths used here)
class PID {
public:
    PID() { reset(); }
    double kp = 0, ki = 0, kd = 0, goal = 0, offset = 0;
    double gain = 1;   // input_.controlGain() in LibBB: multiplies the whole control term (before the offset)
    bool iBounded = false, cBounded = false;
    double iMin = 0, iMax = 0, cMin = 0, cMax = 0;
    double errI = 0;
    void reset() { lastErr_ = errI = lastErrD_ = lastControl_ = 0; dFilter_.reset(); }
    void setIBounds(double a, double b) { iBounded = true; iMin = a; iMax = b; }
    void setIUnbounded() { iBounded = false; }
    void setControlBounds(double a, double b) { cBounded = true; cMin = a; cMax = b; }
    double update(double present, double dt);
private:
    double lastErr_ = 0, lastErrD_ = 0, lastControl_ = 0;
    LowPassFilter dFilter_{5.0, 100};
};

//! Dynamixel-like profile generator (velocity and acceleration limits)
struct ServoProfile {
    double pos = 180, vel = 0;
    double step(double target, double vmax, double amax, double dt);
};

enum DriveMode { MODE_VEL = 0, MODE_POS = 1, MODE_AUTOPOS = 2 };     // the setting
enum DriveState { ST_OFF = 0, ST_VEL = 1, ST_AUTOPOS = 2, ST_POS = 3 };   // = Telemetry::DriveMode
const char* stateName(int st);

//! Floors: rolling resistance of the shell (rough estimates for a ~0.5 m hard sphere)
struct Ground { const char* label; double crr, cRoll; };
static const Ground GROUNDS[] = {
    {"Smooth hard floor", 0, 3.0},
    {"Low-pile office carpet", 0.015, 6.0},
    {"Medium-pile living-room carpet", 0.035, 10.0},
};
static const int NUM_GROUNDS = sizeof(GROUNDS) / sizeof(GROUNDS[0]);

struct Params {
    // Main parameters
    double mp = 4.5;          // kg   pendulum mass
    double l = 0.155;         // m    distance of the pendulum below the sphere centre
    double mh = 0.75;         // kg   head mass (measured)
    // Further mechanics
    double R = 0.253;         // m    sphere radius
    double ms = 3.0;          // kg   sphere shell (thin shell)
    double L = 0.295;         // m    head CoM above the sphere centre (measured)
    double cRoll = 3.0;       // N/(m/s) rolling resistance, viscous
    double crr = 0;           //      rolling resistance coefficient (force = crr * weight), 0 = smooth floor
    double inclineX = 0;      // deg  ground incline, uphill towards +X (the start direction)
    double inclineY = 0;      // deg  ground incline, uphill towards +Z (right of the start direction)
    double bBear = 0.05;      // Nm/(rad/s) bearing friction of the drive
    // Drive motor (at the output, sphere relative to pendulum)
    double tauStall = 30;     // Nm
    double vNoLoad = 2600;    // mm/s no-load speed at PWM 255
    // Servos
    double servoF = 4.0, servoZeta = 0.8;   // Hz, - : servo position loop
    double servoStall = 4.1;  // Nm   (assumption XM430-W350 @12V)
    double servoNoLoad = 46;  // rpm
    // Firmware parameters (BB8Params)
    double driveSpeedKp = 0.05, driveSpeedKi = 0.2, driveSpeedKd = 0.0, driveIBound = 255;
    double balKp = 25, balKi = 0, balKd = 0.2;
    double rollKp = 0.5, rollKi = 0.4, rollKd = 0.4, rollKff = 0.5, rollIMax = 50;
    bool rollDirect = false;
    double driveSpeedMax = 2000, driveSpeedDeadband = 0.01, rollAngleMax = 20;
    double bodyRollRange = 25, bodyRollVel = 500, bodyRollAccel = 60;
    double domePitchRange = 45, domePitchVel = 100, domeRollRange = 20, domeRollVel = 100;   // ranges: +- deg at the dome (servo: x reduction)
    double faDomeAnnealDelay = 0.3, faDomeAnnealTime = 0.5;
    bool rollInhibit = false;
    double domePitchReduction = 2.0;
    double faSpeedSPToDome = 0.01, faRollSPToDome = -0.5, faDomeRollToWeight = -0.32, faDomePitchToWeight = -0.46, faPitchToDome = 0;
    bool domeCompRemoteOnly = true;
    double domeShellMass = 0.6, domeShellL = 0.307, domeHoldG = 1.2;
    double domePitchAccel = 0, domeRollAccel = 0;
    double domeRemoteRate = 60;
    double domeWorldMax = 0;
    bool domeLeanCenter = true;
    double driveDecelLimit = 4500, driveAccelLimit = 1800;
    // Experiment (from D-O's DOSim), all 0 = firmware behaviour: S-curve on the speed ramp (mm/s^3), and the
    // pendulum lean expected at the ramp's acceleration (deg per m/s^2) and speed (deg per m/s) added to the
    // balance goal in velocity mode
    double driveJerk = 0, balFFAccel = 0, balFFSpeed = 0;
    double faAccelToDome = 15, domeAccelTau = 0.5;
    // Experiment, all 0 = firmware behaviour: dome leaning into the motion, feedforward only (no IMU: the dome's
    // weight pulls the IMU, which would move the dome again). domeLeanSP / domeLeanSpeed: dome tilt over the
    // ground, deg per m/s of the ramped speed setpoint / of the encoder speed low-passed with domeLeanTau (s; the
    // encoder turns with the pendulum), + = forward. As D-O's fa_neck_speed_sp / fa_neck_speed: the setpoint leads,
    // the real speed takes over. The upright part is fa_speed_sp_to_dome / fa_accel_to_dome / dome_accel_tau
    // (with the lean feedforward: 0.0176 / 15 / 0.1).
    double domeLeanSP = 0, domeLeanSpeed = 0, domeLeanTau = 0.5;
    // Experiment, 0 = off: lean budget (deg). The ramp's acceleration is limited so that the pendulum's expected
    // lean (balFFAccel * a + balFFSpeed * v, the lean feedforward's model) stays within it -- beyond about the dome
    // pitch range (domePitchRange) the dome can't stay upright and nods back.
    double leanBudget = 0;
    bool domeLeanToWeight = false;   // the lean share counts like the remote's for fa_dome_pitch_to_weight
    double faStaticPitchToDome = 0, faStaticRollToDome = 0, domeStaticTau = 2.0, staticRollGate = 1.0;
    double balStaticPitch = 0;
    bool autoShareClamp = true;
    double faDomeSPAccel = 0;
    double rollReduction = 1.0;
    double rollGoalRamp = 0;
    int rollShaper = 0;
    double rollShaperT = 2.0;
    double rollKpReturn = 0, rollKiReturn = 0, rollReturnWindow = 1.5, rollIBleed = 0.4;
    DriveMode driveMode = MODE_VEL;
    double posKp = 1.2, posKi = 0.2, posKd = 0;
    double autoPosKp = 3, autoPosKi = 0.5, autoPosKd = 0;
    double posStickRange = 1000, autoPosDelay = 0.5, autoPosMaxSpeed = 50, autoPosMaxWait = 1.0;
    double rollKdSpeed = 1000;
    double rollRateCutoff = 15, imuFilterCutoff = 100;
    bool encoderQuantize = true;
    bool turning = true;
    bool gyroscopic = true;   // the spinning shell's gyroscopic torque in turns (rights the droid like the centrifugal force)
};

//! What the remote (or keyboard) commands: vel, roll in [-1, 1]; head angles in servo degrees; headHeld = button 3
struct Input {
    double vel = 0, roll = 0, headP = 0, headR = 0;
    bool headHeld = true, driveOn = true;
};

class BB8Sim {
public:
    explicit BB8Sim(const Params& p = Params()) : p(p) { reset(); }
    void reset();
    void applyParams();
    //! Advances by dt seconds (1 ms physics steps, the firmware every 10 ms)
    void advance(double dt);

    Params p;
    Input input;
    const simcore::Terrain* terrain = nullptr;   //!< the obstacle course, or nullptr
    double terrainOffsetZ = 0;

    // State
    double t = 0, betaP = 0, betaR = 0;
    double domeLeanShare = 0, domeLeanTilt_ = 0, domeLeanV_ = 0;   // the dome lean experiment's share of the dome pitch goal (servo deg), for the readout
    double pq[3], pqd[3], rq[3], rqd[3];
    double wX = 0, wZ = 0, psi = 0, psiDot = 0, aLat = 0;
    // Firmware state
    int driveState = ST_OFF;
    double pwm = 0, speedSP = 0, tilt = 0, rate = 0, headTilt = 0, velRamped = 0, rampAcc = 0, accelCmdF = 0, speedErr = 0;
    double encSpeed = 0, encSpeedFilt = 0, encPos = 0;
    double rollServoGoal = 180, domePGoal = 180, domeRGoal = 180, rollKdEff = 0;
    ServoProfile rollServo, domePServo, domeRServo;
    PID drive, bal, roll, posCtl;
    double shearP = 0, shearR = 0, shear = 0, shearG = 0, shearUse = 0, shearPeak = 0;
    double rollLoad = 0, rollLoadPeak = 0;
    bool rollReturning = false;

    double pitchDeg() const { return (pq[1] + betaP) * R2D; }        // IMU pitch = frame/pendulum, relative to true vertical
    double leanDeg() const { return (rq[0] / p.R - betaR) * R2D; }   // IMU roll = axle lean, relative to true vertical
    double headPitchDeg() const { return (pq[2] - betaP) * R2D; }    // head, absolute
    double headRollDeg() const { return (rq[2] - betaR) * R2D; }
    double relDrive() const { return pq[1] + pq[0] / p.R; }          // sphere relative to the pendulum, rad
    // Pendulum pitch per m/s^2 of acceleration, in degrees (rigid droid, no head motion)
    double pendulumPerAccel() const { double M = p.ms + 2.0 / 3 * p.ms + p.mp + p.mh; return (p.R * M - p.mp * p.l) / (p.mp * G * p.l) * R2D; }
    // Roll: ideal fa_dome_roll_to_weight (head on the axle, pendulum relative to the axle)
    double idealDomeRollToWeight() const { return -(p.mh * p.L) / (p.mp * p.l); }
    // Pitch: the head sits on the pendulum frame and swings with it -> denominator mp*l - mh*L
    double idealDomePitchToWeight() const { return -(p.mh * p.L) / (p.mp * p.l - p.mh * p.L); }

private:
    void switchDrive(int state);
    void configPos();
    void controlStep(double dt);
    double servoTorque(double target, double rel, double relRate, double inertia, double red) const;
    void computeShear();
    void forcesPitch(const double q[3], const double qd[3], double Q[3]);
    void forcesRoll(const double q[3], const double qd[3], double Q[3]);
    void rk4(double q[3], double qd[3], bool pitchPlane, double h, double beta);

    bool betaReady_ = false;
    int driveKey_ = -1;               // -1: none yet; else DriveMode, or 3 = off
    double noInputT_ = 0, posZero_ = 0;
    double encTicks_ = 0;
    LowPassFilter imuPitchF_, imuRollF_, rateF_, encSpeedF_, encPosF_;
    double remoteP_ = 0, remoteR_ = 0, annealP_ = 0, annealR_ = 0, annealT_ = 0, remPs_ = 0, remRs_ = 0;
    double domeCenterP_ = 0, domeCenterR_ = 0, staticP_ = 0, staticR_ = 0;
    double ctrlAcc_ = 0, lastPitchCmd_ = 0;
    double retTimer_ = 0, prevRollGoal_ = 0, retGoalStart_ = 0, retIStart_ = 0, goalRamped_ = 0;
    std::vector<double> goalHist_;
    double tauM_ = 0, tauR_ = 0;
};

} // namespace bb8sim
