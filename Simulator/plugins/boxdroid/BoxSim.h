// BoxSim: simulation of BoxDroid (BBDroids BoxDroid) -- a cube with rounded edges that tumbles over its edges,
// driven by three orthogonal flywheels (BLDC motors spin them up, regulated hydraulic brakes stop them: the
// Cubli principle). The concept, the MuJoCo studies and the controllers it ports are in BBDroids
// BoxDroid/docs and BoxDroid/sim.
//
//  - A rigid body in 3D (position, orientation as a quaternion) with the three flywheels: each spins about one
//    body axis, mounted off centre along that axis; their axial inertia is split off the body's, so motor and
//    brake act as internal torques between wheel and body (Cubli equations of motion).
//  - Ground contact: a cube with rounded edges and corners (radius r) is the Minkowski sum of a smaller cube
//    (half edge a/2 - r) and a sphere of radius r. On a flat floor only its 8 corner spheres can touch, so they
//    are the contacts: spring-damper in the normal direction, and static friction as a tangential spring that
//    slips at mu * normal force, stretched by the contact point's material velocity (so the rounded edge rolls
//    without slipping). Exact for this shape on a plane; a face rests on 4 points (yaw friction at the
//    footprint's corners, as in MuJoCo with few contact points).
//  - Brakes: friction clutches between wheel and body, up to their torque (an optional first-order lag and dead
//    time stand for the hydraulics). Motors: torque-limited, falling to zero at their no-load speed.
//  - Controller (1 kHz): tumble, twist in place, balance on an edge or a corner, waddle (fridge walking) -- the
//    MuJoCo study's TumbleController, TwistController, CornerBalancer and WaddleController.
//  - World frame inside: REP-103 (x forward at the start, y left, z up). The plugin converts to the simulator's.
#pragma once

#include <cmath>
#include <deque>
#include <vector>

namespace boxsim {

constexpr double D2R = M_PI / 180, R2D = 180 / M_PI, G = 9.81, RPM = 60 / (2 * M_PI);

struct V3 {
    double x = 0, y = 0, z = 0;
    V3() {}
    V3(double x, double y, double z): x(x), y(y), z(z) {}
    double& operator[](int i) { return i == 0 ? x : i == 1 ? y : z; }
    double operator[](int i) const { return i == 0 ? x : i == 1 ? y : z; }
    V3 operator+(const V3& b) const { return {x + b.x, y + b.y, z + b.z}; }
    V3 operator-(const V3& b) const { return {x - b.x, y - b.y, z - b.z}; }
    V3 operator-() const { return {-x, -y, -z}; }
    V3 operator*(double k) const { return {x * k, y * k, z * k}; }
    V3& operator+=(const V3& b) { x += b.x; y += b.y; z += b.z; return *this; }
    V3& operator-=(const V3& b) { x -= b.x; y -= b.y; z -= b.z; return *this; }
    double dot(const V3& b) const { return x * b.x + y * b.y + z * b.z; }
    V3 cross(const V3& b) const { return {y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x}; }
    double norm() const { return std::sqrt(dot(*this)); }
};

struct M3 {
    double m[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
    static M3 identity() { M3 r; r.m[0][0] = r.m[1][1] = r.m[2][2] = 1; return r; }
    V3 operator*(const V3& v) const {
        return {m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z, m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
                m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z};
    }
    V3 tmul(const V3& v) const {   // transpose times v
        return {m[0][0] * v.x + m[1][0] * v.y + m[2][0] * v.z, m[0][1] * v.x + m[1][1] * v.y + m[2][1] * v.z,
                m[0][2] * v.x + m[1][2] * v.y + m[2][2] * v.z};
    }
    V3 col(int j) const { return {m[0][j], m[1][j], m[2][j]}; }
    M3 inverse() const;
};

struct Quat {
    double w = 1, x = 0, y = 0, z = 0;
    M3 matrix() const;
    Quat operator*(const Quat& b) const {
        return {w * b.w - x * b.x - y * b.y - z * b.z, w * b.x + x * b.w + y * b.z - z * b.y,
                w * b.y - x * b.z + y * b.w + z * b.x, w * b.z + x * b.y - y * b.x + z * b.w};
    }
    void normalize() { double n = std::sqrt(w * w + x * x + y * y + z * z); w /= n; x /= n; y /= n; z /= n; }
    static Quat axisAngle(const V3& axis, double angle);
};

//! Physics: the droid as built. SI units.
struct Params {
    // Box
    double edge = 0.55;          // m   edge length
    double edgeRadius = 0.0715;  // m   radius of the rounded edges and corners (13 % of the edge)
    double mShell = 12.0;        // kg  frame and panels
    double shellK = 5.0 / 18;    //     shell inertia = shellK * mShell * edge^2 (5/18: thin-walled cube)
    // Flywheels (three, one per body axis, offset from the centre along their axis)
    double mWheel = 3.0;         // kg  each
    double rWheel = 0.16;        // m   radius
    double wheelK = 0.95;        //     axial inertia = wheelK * mWheel * rWheel^2 (1 = thin ring)
    double wheelOffset = 0.18;   // m   from the centre, along the wheel's axis (towards -x, -y, -z)
    double bearing = 0.0005;     // Nm/(rad/s) bearing friction
    // Battery and electronics: one block at (+o, +o, +o), balancing the wheels by default
    double mBatt = 3.0;          // kg
    double battOffset = 0.18;    // m
    // Motors (at the wheel) and brakes
    double motorTorque = 6.0;    // Nm  peak torque at the wheel (63xx outrunner with 1:2 belt)
    double motorNoLoad = 5000;   // rpm no-load speed at the wheel: the torque falls to 0 there
    double motorKp = 5.0;        // Nm/(rad/s) the controllers' speed loop (as in the MuJoCo study)
    double brakeTorque = 150;    // Nm  hydraulic brake at full pressure (well above M g (a/2 - r), ~47 Nm)
    double brakeLag = 0;         // s   pressure build-up: first-order time constant (0: ideal)
    double brakeDelay = 0;       // s   dead time from command to pressure (0: ideal)
    // Ground
    double mu = 0.9;             //     friction coefficient (TPU on a hard floor)
    double contactK = 2e5;       // N/m stiffness of one contact point (normal and tangential)
    double contactZeta = 0.7;    //     damping ratio of one contact point
    int faceGrid = 4;            //     contact spheres per side on each face, besides the corners: a face lying
                                 //     flat bears on n x n + 4 points, the grid as stiff in all as the 4 corners
                                 //     (0: corners only, as MuJoCo's mesh contact)
};

//! The planned firmware's settings (BBDroids BoxDroid/firmware/README.md): what a configurator changes
struct Firmware {
    double tumbleRpm = 2400;     // wheel speed for a tumble (threshold at 150 Nm, 13 %: ~2070)
    double coastTime = 0.5;      // s   at speed before braking
    double twistRpm = 1600;      // wheel speed for a twist in place (~45 degrees at mu 0.9)
    double balKp = 300, balKd = 60, balKh = -3;   // balance on edge or corner: Nm/rad, Nm/(rad/s), 1/s
    double waddleTiltRpm = 1100, waddleYawRpm = 1100, waddleGain = 1.3;
    double waddleDelay = 0;      // s   yaw wheel's brake after the tilt wheel's. The concept says 0.1 s, but the MuJoCo
                                 //     study braked both at once (its hold() brakes the waiting wheel at full torque);
                                 //     0.1 s here lets the box land before it yaws: it slides sideways ~5 cm a cycle
    bool waddleAlternate = true; // rock onto the left and the right edge in turn (cancels the sideways drift)
    double stickThreshold = 0.7; // stick deflection that starts a move
    double stickHold = 0.25;     // s   how long it must stay there
    double fallAngle = 25;       // deg balancing gives up beyond this tilt
    bool respin = true;          // spin the tumble wheel up again during the tumble, the same way: the reaction
                                 //     brakes the fall (softer landing), and the next tumble that way needs only
                                 //     the brake (its axis is still along the tumble axis, so no gyroscopic torque)
    double respinAngle = 45;     // deg of the tumble at which it starts (45: the COM is over the edge)
    double respinHold = 5;       // s   how long the wheel stays at speed afterwards (0: until another move)
    double idleRpm = 0;          // wheel speed between moves, all three wheels, + about their axes (0: braked at
                                 //     rest). A move starts its wheel from there and spins the others down to 0
                                 //     first (their momentum would turn the tumbling box); they spin up again once
                                 //     it has settled. Drive off or stop: all down. Not while balancing
};

//! What the remote (or keyboard) commands
struct Input {
    double fwd = 0, side = 0, twist = 0;           // sticks, -1..1 (side: + = right, twist: + = clockwise)
    bool balance = false, waddle = false, stop = false;
    bool driveOn = true;
};

enum Phase { IDLE, SPINUP, COAST, BRAKE, TUMBLING, TWIST_SPIN, TWIST_BRAKE, SETTLE, BALANCE, WADDLE, SPINDOWN, NUM_PHASES };
const char* phaseName(int p);
enum StartPose { POSE_FACE, POSE_EDGE, POSE_CORNER };

class BoxSim {
public:
    BoxSim() { applyParams(); reset(); }
    void applyParams();          //!< after changing p: masses, inertias, contact points
    void reset();
    void advance(double dt);     //!< in 1 ms control steps (physics: 4 sub-steps each)

    Params p;
    Firmware fw;
    Input input;
    int startPose = POSE_FACE;
    V3 push;                     //!< external force on the COM, world (N): tests, and the simulator's push

    // State
    double t = 0;
    V3 pos, vel;                 // centre of mass, world
    Quat q;                      // body -> world
    V3 omegaB;                   // angular velocity, body frame
    double wheelW[3] = {0, 0, 0};    // wheel speeds relative to the body, rad/s, about +x, +y, +z (body)
    double wheelAng[3] = {0, 0, 0};
    double heading = 0;          // rad: the gyro's integrated yaw (the control frame's "forward"), + = left
    // Controller
    int phase = IDLE;
    int tumbles = 0;
    int waddleCycles = 0;        // waddle cycles completed in the current waddle
    double motorCmd[3] = {0, 0, 0}, brakeCmd[3] = {0, 0, 0};   // what the controller asks for (Nm, 0..1)
    double motorT[3] = {0, 0, 0}, brakeT[3] = {0, 0, 0};       // what acts on the wheels (Nm)
    double tiltDeg = 0;          // balancing: tilt of the support-to-COM line from vertical
    double peakForce = 0;        // N: largest total normal force in the last 2 s (landings)
    double normalForce = 0;      // N: total now
    int contacts = 0;            // corner spheres touching the floor
    const char* moveLabel = "";

    // Derived
    M3 R() const { return q.matrix(); }
    V3 omegaW() const { return R() * omegaB; }
    double totalMass() const { return mass_; }
    double restHeight() const { return p.edge / 2 - comB_.z; }   // COM height resting on the -z face (no sink)
    V3 centreW() const { return pos - R() * comB_; }             // the box's geometric centre, world
    double rpm(int k) const { return wheelW[k] * RPM; }
    //! The body's orientation as yaw (z), roll (x), pitch (y): R = Rz(yaw) Rx(roll) Ry(pitch), as the URDF
    //! model's joints base_yaw -> base_roll -> base_pitch
    void euler(double& yaw, double& roll, double& pitch) const;
    double horizontalSpeed() const { return std::sqrt(vel.x * vel.x + vel.y * vel.y); }
    double brakeHeat = 0;        // J dissipated in the brakes since the start

private:
    void control(double dt);
    void physicsStep(double dt);
    void startTumble(double dirX, double dirY);
    void startTwist(double sign);
    bool settled(double minTime) const;
    void holdIdle();
    bool othersStopped(int a, int b = -1) const;   //!< the wheels other than a and b at rest
    double idleSpeed() const;
    bool respinActive() const;    //!< rad/s: what the wheels run at between moves now
    void brakeWheel(int k) { motorCmd[k] = 0; brakeCmd[k] = 1; }
    double spinTorque(int k, double target) const;
    void balanceTorques(bool& fell);
    int verticalAxis(double& sign) const;
    void place(int pose);

    // mass properties (body frame, about the COM)
    double mass_ = 0, iAx_ = 0;
    V3 comB_;
    M3 I_, Jinv_;                // I_: with the wheels locked; J = I - iAx * 1
    std::vector<V3> sphereB_;    // contact sphere centres relative to the COM, body frame: the 8 corners first,
                                 // then the face grids (all on the inner cube, radius edgeRadius)
    std::vector<V3> stretch_;    // tangential spring stretch per contact (world, horizontal)
    double gridScale_ = 1;       // stiffness and damping of a face-grid sphere relative to a corner's
    double cDamp_ = 0;
    // brake hydraulics
    double brakePress_[3] = {0, 0, 0};
    std::deque<double> brakeQueue_[3];
    // controller state
    double t0_ = 0, stickT_ = 0, twistT_ = 0;
    double quietT_ = 0;          // how long the body has been still (not just at the top of a rock)
    int k_ = 0;                  // the wheel of the current move
    double target_ = 0;
    double lock_[3] = {0, 0, 0};
    bool lastBalance_ = false, lastWaddle_ = false;
    // waddle
    int wStep_ = 0, wTilt_ = 0, wYaw_ = 0;
    double wTiltW_ = 0, wYawW_ = 0, wYaw0_ = 0, wSide_ = 1;
    bool wBraking_[3] = {};
    double peakT_ = 0;
    // respin: the tumble axis (world), the angle turned about it, and the wheel kept at speed for the next tumble
    V3 tumbleAxis_;
    double tumbleAngle_ = 0;
    int preK_ = -1;
    double preW_ = 0, preT_ = 0;
};

} // namespace boxsim
