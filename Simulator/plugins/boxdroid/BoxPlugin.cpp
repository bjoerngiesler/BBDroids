// The BoxDroid plugin (BBSimPlugin.h): BoxSim with the inputs and parameters of the planned firmware (BBDroids
// BoxDroid/firmware/README.md -- there is no firmware yet, so the names are this plugin's), the box's physics as
// a builder would measure it, and telemetry channels in ROS REP-103 (x forward, y left, z up, angles
// counter-clockwise about the axis, radians, metres), as the BoxDroid model (apps/models/BoxDroid) reads them.
#include "BoxSim.h"
#include "PluginSupport.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>

using namespace simcore;
using boxsim::BoxSim;
using boxsim::Params;
using boxsim::Firmware;
using boxsim::M3;
using boxsim::V3;
using boxsim::D2R;
using boxsim::R2D;
using boxsim::RPM;

namespace {

struct Instance {
    BoxSim sim;
    bool driveOn = true;
    // simulator controls for what the keyboard has no keys for: balance (a press toggles it on the remote: here
    // switching it on or off sends one press), waddle (held while on)
    bool ctlBalance = false, ctlWaddle = false;
    int balancePulse = 0;            // ms the balance "button" stays pressed
    bool btnBalance = false, btnWaddle = false, btnStop = false;
    // the model's orientation, reduced by the cube's symmetry (see pose())
    int sym = 0;
};

// ---- the cube's 24 rotations (signed permutation matrices with determinant +1)
struct Sym { M3 m; };
const std::vector<Sym>& symmetries() {
    static std::vector<Sym> s;
    if(s.empty()) {
        int perm[6][3] = {{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}};
        for(auto& p: perm)
            for(int signs = 0; signs < 8; signs++) {
                M3 m;
                for(int i = 0; i < 3; i++) m.m[i][p[i]] = (signs >> i) & 1 ? -1 : 1;
                double det = m.m[0][0] * (m.m[1][1] * m.m[2][2] - m.m[1][2] * m.m[2][1])
                           - m.m[0][1] * (m.m[1][0] * m.m[2][2] - m.m[1][2] * m.m[2][0])
                           + m.m[0][2] * (m.m[1][0] * m.m[2][1] - m.m[1][1] * m.m[2][0]);
                if(det > 0) s.push_back({m});
            }
    }
    return s;
}
M3 mul(const M3& a, const M3& b) {
    M3 r;
    for(int i = 0; i < 3; i++) for(int j = 0; j < 3; j++) for(int k = 0; k < 3; k++) r.m[i][j] += a.m[i][k] * b.m[k][j];
    return r;
}

// The model's pose: the body's rotation R times the cube rotation S that brings the face nearest the top up
// (largest (R S)_zz, so the tilt stays below 54.7 degrees), of those the one whose yaw is nearest the last one --
// the same cube, and Euler angles R S = Rz(yaw) Rx(roll) Ry(pitch) without their singularity at roll 90 degrees.
// The choice is cached per instance (read_channels is const in spirit: the cache only avoids flicker between
// equally good choices).
struct Pose { double yaw, roll, pitch, z; };
Pose pose(const Instance& in) {
    const BoxSim& s = in.sim;
    M3 r = s.R();
    const auto& sy = symmetries();
    double best = -2;
    for(const auto& x: sy) best = std::max(best, mul(r, x.m).m[2][2]);
    Pose out{0, 0, 0, 0};
    double bestYaw = 1e9;
    int& keep = const_cast<int&>(in.sym);
    double lastYaw = 0;
    {   // the last choice's yaw
        M3 l = mul(r, sy[keep].m);
        lastYaw = std::atan2(-l.m[0][1], l.m[1][1]);
    }
    for(int i = 0; i < (int)sy.size(); i++) {
        M3 m = mul(r, sy[i].m);
        if(m.m[2][2] < best - 1e-6) continue;
        double yaw = std::atan2(-m.m[0][1], m.m[1][1]);
        double d = std::fabs(wrapPi(yaw - lastYaw));
        if(i == keep) d -= 1e-3;   // keep the last one on a tie
        if(d < bestYaw) {
            bestYaw = d; keep = i;
            out.yaw = yaw;
            out.roll = std::asin(std::max(-1.0, std::min(1.0, m.m[2][1])));
            out.pitch = std::atan2(-m.m[2][0], m.m[2][2]);
        }
    }
    out.z = s.centreW().z - s.p.edge / 2;
    return out;
}

// ---- inputs: default axis layout (BBRTypes.h); the secondary (right) remote's axes are + 19
#define I_CEN {-100, -50, 0, 50, 100}
#define I_POS {0, 25, 50, 75, 100}
const BBSimInput INPUTS[] = {
    {"tumble_fwd", 1, I_CEN, 1, BBSIM_KEY_UPDOWN, 4},     // primary stick: tumble towards where it points
    {"tumble_side", 0, I_CEN, 1, BBSIM_KEY_LEFTRIGHT, 4},
    {"twist", 0 + 19, I_CEN, 1, BBSIM_KEY_QE, 4},     // secondary stick, horizontal: twist in place (+ = right)
    {"balance", 11, I_POS, 0, 0, 0},                  // button 1: balance on the edge or corner it stands on (toggle)
    {"waddle", 12, I_POS, 0, 0, 0},                   // button 2: waddle forward while held
    {"stop", 13, I_POS, 0, 0, 0},                     // button 3: spin the wheels down, brakes on
};
enum { IN_FWD, IN_SIDE, IN_TWIST, IN_BALANCE, IN_WADDLE, IN_STOP, NUM_INPUTS = sizeof(INPUTS) / sizeof(INPUTS[0]) };

// ---- parameters
using Def = ParamDef<Instance>;

Def fw(const char* group, const char* name, double Firmware::* f, double lo, double hi, double step, const char* unit, const char* help) {
    return {{group, name, nullptr, unit, help, BBSIM_FIRMWARE, BBSIM_FLOAT, lo, hi, step, Firmware().*f, nullptr, 1},
            [f](const Instance& s) { return s.sim.fw.*f; },
            [f](Instance& s, double v) { s.sim.fw.*f = v; }};
}
Def fwBool(const char* group, const char* name, bool Firmware::* f, const char* help) {
    return {{group, name, nullptr, "", help, BBSIM_FIRMWARE, BBSIM_BOOL, 0, 1, 1, Firmware().*f ? 1.0 : 0.0, nullptr, 1},
            [f](const Instance& s) { return s.sim.fw.*f ? 1.0 : 0.0; },
            [f](Instance& s, double v) { s.sim.fw.*f = v != 0; }};
}
// a physics parameter in the unit shown (value = SI * k)
Def phys(const char* section, const char* key, const char* label, double Params::* f, double lo, double hi, double step,
         const char* unit, const char* help, double k = 1) {
    return {{section, key, label, unit, help, BBSIM_PHYSICS, BBSIM_FLOAT, lo, hi, step, Params().*f * k, nullptr, 1},
            [f, k](const Instance& s) { return s.sim.p.*f * k; },
            [f, k](Instance& s, double v) { s.sim.p.*f = v / k; s.sim.applyParams(); }};
}

std::vector<Def> makeParams() {
    using F = Firmware;
    using P = Params;
    std::vector<Def> d = {
        fw("move", "tumble_rpm", &F::tumbleRpm, 500, 5000, 50, "rpm", "Wheel speed for a tumble (the threshold is ~2050 rpm at 150 Nm brake torque)"),
        fw("move", "coast_time", &F::coastTime, 0, 3, 0.05, "s", "Time at speed before braking"),
        fwBool("move", "respin", &F::respin,
               "Spin the tumble wheel up again during the tumble, the same way: softer landing, and the next tumble that way only needs the brake"),
        fw("move", "respin_angle", &F::respinAngle, 0, 90, 1, "deg", "Respin: from this angle of the tumble on (45: the COM is over the edge; earlier can stop the tumble)"),
        fw("move", "respin_hold", &F::respinHold, 0, 60, 0.5, "s", "Respin: how long the wheel stays at speed afterwards, waiting for the next tumble (0: until another move)"),
        fw("move", "idle_rpm", &F::idleRpm, 0, 3000, 50, "rpm",
           "Wheel speed between moves (0: braked). A move spins the wheels it doesn't use down first: their momentum would turn the tumbling box"),
        fw("move", "twist_rpm", &F::twistRpm, 200, 4000, 50, "rpm", "Wheel speed for a twist in place (1600: ~45 degrees at mu 0.9)"),
        fw("balance", "bal_kp", &F::balKp, 0, 1500, 10, "Nm/rad", "Balance on an edge or corner: torque per tilt"),
        fw("balance", "bal_kd", &F::balKd, 0, 300, 2, "Nm s/rad", "Balance: torque per tilt rate"),
        fw("balance", "bal_kh", &F::balKh, -20, 0, 0.1, "1/s", "Balance: wheel momentum feedback (keeps the wheels from running away)"),
        fw("balance", "fall_angle", &F::fallAngle, 5, 45, 1, "deg", "Balancing gives up beyond this tilt"),
        fw("waddle", "waddle_tilt_rpm", &F::waddleTiltRpm, 200, 3000, 50, "rpm", "Waddle: the tilt wheel's speed (rocks the box onto an edge)"),
        fw("waddle", "waddle_yaw_rpm", &F::waddleYawRpm, 200, 3000, 50, "rpm", "Waddle: the yaw wheel's speed (swings it about the edge)"),
        fw("waddle", "waddle_gain", &F::waddleGain, 0, 3, 0.05, "", "Waddle: steering back to the heading at the start"),
        fw("waddle", "waddle_delay", &F::waddleDelay, 0, 0.3, 0.01, "s",
           "Waddle: the yaw wheel's brake after the tilt wheel's (0: together, as the MuJoCo study; 0.1 lets the box land first: it drifts sideways)"),
        fwBool("waddle", "waddle_alternate", &F::waddleAlternate, "Waddle: rock onto the left and the right edge in turn"),
        fw("input", "stick_threshold", &F::stickThreshold, 0.2, 1, 0.05, "", "Stick deflection that starts a move"),
        fw("input", "stick_hold", &F::stickHold, 0, 1, 0.05, "s", "How long the stick must stay there"),
    };

    // ---- simulator controls
    d.push_back({{"Simulation", "start_pose", "Start on", "", "How the box stands at the start (and now: changing it restarts). "
                  "On an edge or a corner it balances from the start",
                  BBSIM_CONTROL, BBSIM_CHOICE, 0, 2, 1, boxsim::POSE_FACE, "Face|Edge|Corner", 1},
                 [](const Instance& s) { return double(s.sim.startPose); },
                 [](Instance& s, double v) {
                     int m = int(v);
                     if(m >= 0 && m <= 2 && m != s.sim.startPose) { s.sim.startPose = m; s.sim.reset(); s.sim.input.driveOn = s.driveOn; }
                 }});
    d.push_back({{"Simulation", "balance", "Balance (button 1)", "", "On: balance on the edge or corner the box stands on; off: stop balancing",
                  BBSIM_CONTROL, BBSIM_BOOL, 0, 1, 1, 0, nullptr, 1},
                 [](const Instance& s) { return s.sim.phase == boxsim::BALANCE ? 1.0 : 0.0; },
                 [](Instance& s, double v) { if((v != 0) != (s.sim.phase == boxsim::BALANCE)) s.balancePulse = 20; }});
    d.push_back({{"Simulation", "waddle", "Waddle (button 2)", "", "Waddle forward while on",
                  BBSIM_CONTROL, BBSIM_BOOL, 0, 1, 1, 0, nullptr, 1},
                 [](const Instance& s) { return s.ctlWaddle ? 1.0 : 0.0; },
                 [](Instance& s, double v) { s.ctlWaddle = v != 0; }});

    // ---- physics (private to the simulator)
    for(Def x: {
        phys("Box", "edge", "Edge length", &P::edge, 0.25, 1.2, 0.005, "m", ""),
        phys("Box", "edgeRadius", "Radius of edges and corners", &P::edgeRadius, 0.005, 0.25, 0.0005, "m",
             "The rounding; it sets the tumble threshold (the COM must rise over the edge's centre): less radius, more speed needed"),
        phys("Box", "mShell", "Shell mass (frame and panels)", &P::mShell, 1, 60, 0.5, "kg", ""),
        phys("Box", "shellK", "Shell inertia factor", &P::shellK, 0.1, 0.5, 0.005, "", "I = k m edge^2: 5/18 = 0.278 thin-walled cube, 1/6 solid"),
        phys("Flywheels", "mWheel", "Flywheel mass (each)", &P::mWheel, 0.2, 15, 0.1, "kg", ""),
        phys("Flywheels", "rWheel", "Flywheel radius", &P::rWheel, 0.03, 0.4, 0.002, "m", ""),
        phys("Flywheels", "wheelK", "Flywheel inertia factor", &P::wheelK, 0.3, 1, 0.01, "", "Axial inertia = k m r^2: 1 thin ring, 0.5 disc"),
        phys("Flywheels", "wheelOffset", "Offset from the centre", &P::wheelOffset, 0, 0.4, 0.005, "m", "Along each wheel's axis (towards -x, -y, -z)"),
        phys("Flywheels", "bearing", "Bearing friction", &P::bearing, 0, 0.02, 0.0001, "Nm/(rad/s)", ""),
        phys("Flywheels", "mBatt", "Battery and electronics mass", &P::mBatt, 0, 20, 0.1, "kg", "One block at (+o, +o, +o): balances the wheels"),
        phys("Flywheels", "battOffset", "Battery offset", &P::battOffset, 0, 0.4, 0.005, "m", ""),
        phys("Motors and brakes", "motorTorque", "Motor torque at the wheel", &P::motorTorque, 0.5, 30, 0.1, "Nm", ""),
        phys("Motors and brakes", "motorNoLoad", "Motor no-load speed at the wheel", &P::motorNoLoad, 500, 12000, 50, "rpm",
             "The flywheels' top speed: the torque falls to 0 there"),
        phys("Motors and brakes", "motorKp", "Speed loop gain", &P::motorKp, 0.1, 30, 0.1, "Nm/(rad/s)", ""),
        phys("Motors and brakes", "brakeTorque", "Brake torque (full pressure)", &P::brakeTorque, 10, 1000, 5, "Nm",
             "More torque: a shorter, harder stop, so less wheel speed for a tumble"),
        phys("Motors and brakes", "brakeLag", "Brake pressure build-up", &P::brakeLag, 0, 0.2, 0.002, "s", "First-order time constant (0: ideal)"),
        phys("Motors and brakes", "brakeDelay", "Brake dead time", &P::brakeDelay, 0, 0.2, 0.002, "s", ""),
        phys("Ground", "mu", "Friction coefficient", &P::mu, 0.05, 1.5, 0.01, "", "0.9: TPU on a hard floor"),
        phys("Ground", "contactK", "Contact stiffness (per point)", &P::contactK, 1e4, 2e6, 1e4, "N/m", ""),
        phys("Ground", "contactZeta", "Contact damping ratio", &P::contactZeta, 0.05, 2, 0.05, "", ""),
    }) d.push_back(x);
    d.push_back({{"Ground", "faceGrid", "Face contact points per side", "", "A face lying flat bears on n x n + 4 points (0: corners only, as MuJoCo's mesh contact)",
                  BBSIM_PHYSICS, BBSIM_INT, 0, 8, 1, double(Params().faceGrid), nullptr, 1},
                 [](const Instance& s) { return double(s.sim.p.faceGrid); },
                 [](Instance& s, double v) { s.sim.p.faceGrid = std::max(0, std::min(8, int(v))); s.sim.applyParams(); }});
    return d;
}

const std::vector<Def>& params() { static std::vector<Def> p = makeParams(); return p; }
const std::vector<BBSimParam>& paramInfo() { static std::vector<BBSimParam> p = paramInfos(params()); return p; }

// ---- telemetry channels (units: BBRTelemetry.h)
enum { U_NONE = 0, U_RAD, U_RAD_S, U_DEG, U_DEG_S, U_M, U_M_S, U_M_S2, U_MM, U_MM_S, U_A, U_V, U_W, U_NM, U_PERCENT, U_PWM };
double forwardSpeed(const BoxSim& s) { return s.vel.x * std::cos(s.heading) + s.vel.y * std::sin(s.heading); }
struct Channel { BBSimChannel info; double (*get)(const Instance&); };
const Channel CHANNELS[] = {
    // Base: the box's centre over ground from the start, and the gyro heading (the control frame's forward)
    {{"base", "x", U_M, 0.01f}, [](const Instance& s) { return s.sim.centreW().x; }},
    {{"base", "y", U_M, 0.01f}, [](const Instance& s) { return s.sim.centreW().y; }},
    {{"base", "yaw", U_RAD, 0.001f}, [](const Instance& s) { return wrapPi(s.sim.heading); }},
    {{"base", "speed", U_M_S, 0.001f}, [](const Instance& s) { return forwardSpeed(s.sim); }},
    {{"base", "yaw_rate", U_RAD_S, 0.001f}, [](const Instance& s) { return s.sim.omegaW().z; }},
    // Pose: the model's joints -- the orientation reduced by the cube's symmetry (see pose()), the centre's
    // height above edge/2
    {{"pose", "yaw", U_RAD, 0.001f}, [](const Instance& s) { return pose(s).yaw; }},
    {{"pose", "roll", U_RAD, 0.001f}, [](const Instance& s) { return pose(s).roll; }},
    {{"pose", "pitch", U_RAD, 0.001f}, [](const Instance& s) { return pose(s).pitch; }},
    {{"pose", "z", U_M, 0.001f}, [](const Instance& s) { return pose(s).z; }},
    // Body
    {{"body", "tilt", U_RAD, 0.001f}, [](const Instance& s) { return s.sim.tiltDeg * D2R; }},   // balancing: support-to-COM from vertical
    {{"body", "rate", U_RAD_S, 0.001f}, [](const Instance& s) { return s.sim.omegaB.norm(); }},
    // Wheels (relative to the body, about the body's +x, +y, +z), motor and brake torques
    {{"wheel", "x_vel", U_RAD_S, 0.01f}, [](const Instance& s) { return s.sim.wheelW[0]; }},
    {{"wheel", "y_vel", U_RAD_S, 0.01f}, [](const Instance& s) { return s.sim.wheelW[1]; }},
    {{"wheel", "z_vel", U_RAD_S, 0.01f}, [](const Instance& s) { return s.sim.wheelW[2]; }},
    {{"wheel", "x_motor", U_NM, 0.01f}, [](const Instance& s) { return s.sim.motorT[0]; }},
    {{"wheel", "y_motor", U_NM, 0.01f}, [](const Instance& s) { return s.sim.motorT[1]; }},
    {{"wheel", "z_motor", U_NM, 0.01f}, [](const Instance& s) { return s.sim.motorT[2]; }},
    {{"wheel", "x_brake", U_NM, 0.1f}, [](const Instance& s) { return s.sim.brakeT[0]; }},
    {{"wheel", "y_brake", U_NM, 0.1f}, [](const Instance& s) { return s.sim.brakeT[1]; }},
    {{"wheel", "z_brake", U_NM, 0.1f}, [](const Instance& s) { return s.sim.brakeT[2]; }},
    // Controller and contact
    {{"ctrl", "phase", U_NONE, 1.0f}, [](const Instance& s) { return double(s.sim.phase); }},
    {{"ctrl", "tumbles", U_NONE, 1.0f}, [](const Instance& s) { return double(s.sim.tumbles); }},
    {{"ctrl", "contacts", U_NONE, 1.0f}, [](const Instance& s) { return double(s.sim.contacts); }},
    {{"ctrl", "normal_force", U_NONE, 1.0f}, [](const Instance& s) { return s.sim.normalForce; }},   // N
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
void reset(BBSimInstance* s) {
    Instance& in = *I(s);
    in.sim.reset();
    in.sim.input = boxsim::Input();
    in.sim.input.driveOn = in.driveOn;
    in.balancePulse = 0; in.ctlWaddle = false; in.sym = 0;
}
double getParam(BBSimInstance* s, int i) { return i >= 0 && i < (int)params().size() ? params()[i].get(*I(s)) : 0; }
void setParam(BBSimInstance* s, int i, double v) { if(i >= 0 && i < (int)params().size()) params()[i].set(*I(s), v); }

void setInputs(BBSimInstance* s, const double* v, int) {
    Instance& in = *I(s);
    in.sim.input.fwd = clamp1(v[IN_FWD]);
    in.sim.input.side = clamp1(v[IN_SIDE]);
    in.sim.input.twist = clamp1(v[IN_TWIST]);
    in.btnBalance = v[IN_BALANCE] > 0.5; in.btnWaddle = v[IN_WADDLE] > 0.5; in.btnStop = v[IN_STOP] > 0.5;
}
void setDriveOn(BBSimInstance* s, int on) { I(s)->driveOn = on != 0; I(s)->sim.input.driveOn = on != 0; }
// The box simulation knows only a flat floor (the obstacle course's ramps and seesaw don't tip it)
void setTerrain(BBSimInstance*, BBSimGradientFn, void*) {}
void advance(BBSimInstance* s, double dt) {
    Instance& in = *I(s);
    int steps = (int)std::lround(dt * 1000);
    for(int i = 0; i < steps; i++) {
        in.sim.input.balance = in.btnBalance || in.balancePulse > 0;
        in.sim.input.waddle = in.btnWaddle || in.ctlWaddle;
        in.sim.input.stop = in.btnStop;
        if(in.balancePulse > 0) in.balancePulse--;
        in.sim.advance(0.001);
    }
}

void getState(BBSimInstance* s, BBSimState* o) {
    const Instance& in = *I(s);
    const BoxSim& d = in.sim;
    V3 c = d.centreW();
    Pose ps = pose(in);
    o->t = d.t; o->x = c.x; o->z = -c.y; o->yaw = -d.heading;
    o->speed = forwardSpeed(d);
    o->telSpeed = o->speed;
    o->telPitch = ps.pitch * R2D; o->telRoll = ps.roll * R2D;
    o->telHeading = wrap360(-d.heading * R2D);
    o->telMode = d.input.driveOn ? 1 : 0;
    o->mass = d.totalMass();
    o->contactRadius = d.p.edge * 0.7;
    o->modelHeight = 0;   // the model's origin is on the ground (base_z lifts the box)
}
void readChannels(BBSimInstance* s, double* out) {
    const Instance& in = *I(s);
    for(int i = 0; i < NUM_CHANNELS; i++) out[i] = CHANNELS[i].get(in);
}

int readout(BBSimInstance* s, int i, const char** label, char* b, int n) {
    const Instance& in = *I(s);
    const BoxSim& d = in.sim;
    switch(i) {
    case 0: *label = "Phase"; snprintf(b, n, "%s", boxsim::phaseName(d.phase)); return 1;
    case 1: *label = "Message"; if(!*d.moveLabel) return 0; snprintf(b, n, "%s", d.moveLabel); return 1;
    case 2: *label = "Wheels x / y / z"; snprintf(b, n, "%.0f / %.0f / %.0f rpm", d.rpm(0), d.rpm(1), d.rpm(2)); return 1;
    case 3: *label = "Tumbles / waddle cycles"; snprintf(b, n, "%d / %d", d.tumbles, d.waddleCycles); return 1;
    case 4: *label = "Position (centre)"; { V3 c = d.centreW(); snprintf(b, n, "x %.2f  y %.2f m", c.x, c.y); } return 1;
    case 5: *label = "Heading (gyro)"; snprintf(b, n, "%.1f deg", d.heading * R2D); return 1;
    case 6: *label = "Contacts / normal force"; snprintf(b, n, "%d / %.0f N", d.contacts, d.normalForce); return 1;
    case 7: *label = "Peak force (last 2 s)"; snprintf(b, n, "%.0f N", d.peakForce); return 1;
    case 8: *label = "Balance tilt"; if(d.phase != boxsim::BALANCE) return 0; snprintf(b, n, "%.1f deg", d.tiltDeg); return 1;
    case 9: *label = "Brake heat"; snprintf(b, n, "%.1f kJ", d.brakeHeat / 1000); return 1;
    case 10: *label = "Mass"; snprintf(b, n, "%.1f kg", d.totalMass()); return 1;
    }
    return 0;
}

const BBSimPlotSeries* plot() {
    static BBSimPlotSeries p[3] = {
        {"wheel x", channelIndex("wheel", "x_vel"), RPM},
        {"wheel y", channelIndex("wheel", "y_vel"), RPM},
        {"wheel z", channelIndex("wheel", "z_vel"), RPM},
    };
    return p;
}

} // namespace

extern "C" BBSIM_EXPORT const BBSimPlugin* bbsim_plugin(void) {
    static BBSimPlugin p;
    if(p.apiVersion == 0) {
        p.apiVersion = BBSIM_API_VERSION;
        p.id = "boxdroid";
        p.title = "BoxDroid";
        p.defaultName = "BoxSim";
        p.modelName = "BoxDroid";
        p.droidType = 0;   // DROID_TYPE_UNKNOWN: none fits a tumbling cube
        p.keyHelp = "Arrows tumble (hold), Q/E twist; balance and waddle in the panel";
        p.numInputs = NUM_INPUTS; p.inputs = INPUTS;
        p.numParams = (int)paramInfo().size(); p.params = paramInfo().data();
        p.numChannels = NUM_CHANNELS; p.channels = channelInfo().data();
        p.numPlot = 3; p.plot = plot(); p.plotTitle = "Flywheels, last 10 s"; p.plotUnit = "rpm"; p.plotRange = 2500;
        p.numReadouts = 11;
        p.cameraDistance = 2.2;
        p.create = create; p.destroy = destroy; p.reset = reset;
        p.get_param = getParam; p.set_param = setParam;
        p.set_inputs = setInputs; p.set_drive_on = setDriveOn; p.set_terrain = setTerrain;
        p.advance = advance; p.get_state = getState; p.read_channels = readChannels; p.readout = readout;
    }
    return &p;
}
