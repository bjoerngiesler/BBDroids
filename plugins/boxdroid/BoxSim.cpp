// BoxSim: see BoxSim.h
#include "BoxSim.h"

#include <algorithm>

namespace boxsim {

static double clampT(double v, double lim) { return v < -lim ? -lim : v > lim ? lim : v; }
static double sgn(double v) { return v < 0 ? -1 : 1; }

const char* phaseName(int p) {
    static const char* names[NUM_PHASES] = {"idle", "spin up", "coast", "brake", "tumbling", "twist: spin up",
                                            "twist: brake", "settle", "balance", "waddle", "spin down"};
    return p >= 0 && p < NUM_PHASES ? names[p] : "?";
}

// ---- small maths

M3 M3::inverse() const {
    const double (*a)[3] = m;
    double det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
                 a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    M3 r;
    r.m[0][0] = (a[1][1] * a[2][2] - a[1][2] * a[2][1]) / det;
    r.m[0][1] = (a[0][2] * a[2][1] - a[0][1] * a[2][2]) / det;
    r.m[0][2] = (a[0][1] * a[1][2] - a[0][2] * a[1][1]) / det;
    r.m[1][0] = (a[1][2] * a[2][0] - a[1][0] * a[2][2]) / det;
    r.m[1][1] = (a[0][0] * a[2][2] - a[0][2] * a[2][0]) / det;
    r.m[1][2] = (a[0][2] * a[1][0] - a[0][0] * a[1][2]) / det;
    r.m[2][0] = (a[1][0] * a[2][1] - a[1][1] * a[2][0]) / det;
    r.m[2][1] = (a[0][1] * a[2][0] - a[0][0] * a[2][1]) / det;
    r.m[2][2] = (a[0][0] * a[1][1] - a[0][1] * a[1][0]) / det;
    return r;
}

M3 Quat::matrix() const {
    M3 r;
    r.m[0][0] = 1 - 2 * (y * y + z * z); r.m[0][1] = 2 * (x * y - w * z);     r.m[0][2] = 2 * (x * z + w * y);
    r.m[1][0] = 2 * (x * y + w * z);     r.m[1][1] = 1 - 2 * (x * x + z * z); r.m[1][2] = 2 * (y * z - w * x);
    r.m[2][0] = 2 * (x * z - w * y);     r.m[2][1] = 2 * (y * z + w * x);     r.m[2][2] = 1 - 2 * (x * x + y * y);
    return r;
}

Quat Quat::axisAngle(const V3& axis, double angle) {
    double n = axis.norm();
    if(n < 1e-12) return Quat();
    double s = std::sin(angle / 2) / n;
    return {std::cos(angle / 2), axis.x * s, axis.y * s, axis.z * s};
}

// parallel-axis: inertia of a point mass m at p, about the origin
static void addPointInertia(M3& I, double m, const V3& p) {
    double pp = p.dot(p);
    for(int i = 0; i < 3; i++)
        for(int j = 0; j < 3; j++) I.m[i][j] += m * ((i == j ? pp : 0) - p[i] * p[j]);
}

// ---- set-up

void BoxSim::applyParams() {
    double H = p.edge / 2;
    p.edgeRadius = std::max(0.0, std::min(p.edgeRadius, 0.45 * p.edge));
    iAx_ = p.wheelK * p.mWheel * p.rWheel * p.rWheel;
    double iTr = 0.5 * iAx_;
    // inertia about the geometric centre, then about the COM
    M3 I;
    double is = p.shellK * p.mShell * p.edge * p.edge;
    I.m[0][0] = I.m[1][1] = I.m[2][2] = is;
    double m = p.mShell;
    V3 mp;
    for(int k = 0; k < 3; k++) {
        V3 e; e[k] = 1;
        V3 pk = e * -p.wheelOffset;
        for(int i = 0; i < 3; i++) I.m[i][i] += i == k ? iAx_ : iTr;
        addPointInertia(I, p.mWheel, pk);
        m += p.mWheel; mp += pk * p.mWheel;
    }
    V3 pb(p.battOffset, p.battOffset, p.battOffset);
    double ib = p.mBatt * 0.1 * 0.1 / 6;   // a 10 cm block
    for(int i = 0; i < 3; i++) I.m[i][i] += ib;
    addPointInertia(I, p.mBatt, pb);
    m += p.mBatt; mp += pb * p.mBatt;
    mass_ = m;
    comB_ = mp * (1 / m);
    addPointInertia(I, -m, comB_);   // shift to the COM
    I_ = I;
    M3 J = I;
    for(int i = 0; i < 3; i++) J.m[i][i] -= iAx_;
    Jinv_ = J.inverse();
    double c = H - p.edgeRadius;
    sphereB_.clear();
    for(int i = 0; i < 8; i++) sphereB_.push_back(V3((i & 1) ? c : -c, (i & 2) ? c : -c, (i & 4) ? c : -c) - comB_);
    // face grids: cell centres of n x n on each face of the inner cube
    int n = std::max(0, std::min(p.faceGrid, 12));
    for(int a = 0; a < 3; a++)
        for(int side = -1; side <= 1; side += 2)
            for(int i = 0; i < n; i++)
                for(int j = 0; j < n; j++) {
                    V3 v;
                    v[a] = side * c;
                    v[(a + 1) % 3] = -c + (i + 0.5) * 2 * c / n;
                    v[(a + 2) % 3] = -c + (j + 0.5) * 2 * c / n;
                    sphereB_.push_back(v - comB_);
                }
    stretch_.assign(sphereB_.size(), V3());
    gridScale_ = n > 0 ? 4.0 / (n * n) : 1;
    cDamp_ = 2 * p.contactZeta * std::sqrt(p.contactK * mass_ / 4);
}

void BoxSim::place(int pose) {
    q = Quat();
    if(pose == POSE_EDGE) q = Quat::axisAngle(V3(1, 0, 0), (45 + 1.0) * D2R);   // on the edge along x, slightly off
    else if(pose == POSE_CORNER) {
        // the (-,-,-) corner down, the body diagonal vertical, plus a small tilt (as the MuJoCo study)
        double th = std::acos(1 / std::sqrt(3.0)) + 1.5 * D2R;
        q = Quat::axisAngle(V3(1, -1, 0), th);
    }
    M3 r = q.matrix();
    double c = p.edge / 2 - p.edgeRadius, minZ = 1e9;
    for(int i = 0; i < 8; i++) {
        V3 s((i & 1) ? c : -c, (i & 2) ? c : -c, (i & 4) ? c : -c);
        minZ = std::min(minZ, (r * s).z);
    }
    double sink = mass_ * G / ((p.faceGrid > 0 ? 8 : 4) * p.contactK);
    V3 centre(0, 0, p.edgeRadius - minZ - (pose == POSE_FACE ? sink : -0.0005));
    pos = centre + r * comB_;
}

void BoxSim::reset() {
    t = 0; vel = V3(); omegaB = V3();
    for(int k = 0; k < 3; k++) { wheelW[k] = wheelAng[k] = 0; motorCmd[k] = motorT[k] = brakeT[k] = 0; brakeCmd[k] = 1;
                                 brakePress_[k] = 1; brakeQueue_[k].clear(); lock_[k] = 0; }
    for(auto& st: stretch_) st = V3();
    heading = 0; tumbles = 0; peakForce = normalForce = 0; peakT_ = 0; brakeHeat = 0;
    stickT_ = twistT_ = quietT_ = 0; lastBalance_ = lastWaddle_ = false;
    place(startPose);
    phase = startPose == POSE_FACE ? IDLE : BALANCE;
    t0_ = 0; moveLabel = ""; preK_ = -1; tumbleAngle_ = 0;
}

void BoxSim::euler(double& yaw, double& roll, double& pitch) const {
    M3 r = R();
    double s = std::max(-1.0, std::min(1.0, r.m[2][1]));
    roll = std::asin(s);
    if(std::fabs(s) < 0.999999) {
        pitch = std::atan2(-r.m[2][0], r.m[2][2]);
        yaw = std::atan2(-r.m[0][1], r.m[1][1]);
    } else {   // roll at +-90 degrees: yaw and pitch turn about the same axis; put it all in yaw
        pitch = 0;
        yaw = std::atan2(r.m[1][0], r.m[0][0]);
    }
}

// ---- controller

bool BoxSim::settled(double minTime) const {
    // still for a while: a box rocking on an edge after landing stops for an instant at the top
    return t - t0_ > minTime && quietT_ > 0.25;
}

double BoxSim::idleSpeed() const {
    return fw.idleRpm > 0 && input.driveOn && !input.stop ? fw.idleRpm / RPM : 0;
}

bool BoxSim::respinActive() const {
    return preK_ >= 0 && input.driveOn && !input.stop && (fw.respinHold <= 0 || t - preT_ < fw.respinHold);
}

void BoxSim::holdIdle() {
    // between moves: the idle speed (or braked); during a move, the wheels it doesn't use down to 0 with their
    // motors, then braked -- their momentum would turn the tumbling box (gyroscopic torque, w x h)
    double w0 = phase == IDLE ? idleSpeed() : 0;
    for(int k = 0; k < 3; k++) {
        if(phase == IDLE && k == preK_ && respinActive()) { motorCmd[k] = spinTorque(k, preW_); brakeCmd[k] = 0; }
        else if(w0 != 0) { motorCmd[k] = spinTorque(k, w0); brakeCmd[k] = 0; }
        else if(std::fabs(wheelW[k]) > 2) { motorCmd[k] = spinTorque(k, 0); brakeCmd[k] = 0; }
        else brakeWheel(k);
    }
}

bool BoxSim::othersStopped(int a, int b) const {
    for(int k = 0; k < 3; k++) if(k != a && k != b && std::fabs(wheelW[k]) > 0.3) return false;
    return true;
}

double BoxSim::spinTorque(int k, double target) const {
    return clampT(p.motorKp * (target - wheelW[k]), p.motorTorque);
}

int BoxSim::verticalAxis(double& sign) const {
    M3 r = R();
    int k = 0;
    for(int i = 1; i < 3; i++) if(std::fabs(r.m[2][i]) > std::fabs(r.m[2][k])) k = i;
    sign = sgn(r.m[2][k]);
    return k;
}

void BoxSim::startTumble(double dx, double dy) {
    // rotation axis for tipping towards (dx, dy): z x d; the wheel most parallel to it (TumbleController)
    V3 n(-dy, dx, 0);
    V3 proj = R().tmul(n);
    int k = 0;
    for(int i = 1; i < 3; i++) if(std::fabs(proj[i]) > std::fabs(proj[k])) k = i;
    k_ = k;
    target_ = sgn(proj[k]) * fw.tumbleRpm / RPM;
    tumbleAxis_ = n * (1 / n.norm());
    bool ready = k == preK_ && respinActive() && sgn(preW_) == sgn(target_);
    preK_ = -1;
    phase = SPINUP; t0_ = t;
    if(ready && std::fabs(target_ - wheelW[k]) < 0.5) { phase = COAST; t0_ = t - fw.coastTime; }   // spun up already
}

void BoxSim::startTwist(double sign) {
    // spin the vertical wheel, then brake it: the body yaws the way the wheel spun (+ = clockwise, to the right)
    double sv;
    k_ = verticalAxis(sv);
    target_ = -sv * sign * fw.twistRpm / RPM;
    phase = TWIST_SPIN; t0_ = t;
}

void BoxSim::balanceTorques(bool& fell) {
    // CornerBalancer, for whatever touches: the support is the mean of the lowest corner spheres' centres
    M3 r = R();
    V3 cs[8];
    double minZ = 1e9;
    for(int i = 0; i < 8; i++) { cs[i] = pos + r * sphereB_[i]; minZ = std::min(minZ, cs[i].z); }
    V3 sup; int n = 0;
    for(int i = 0; i < 8; i++) if(cs[i].z < minZ + 0.01) { sup += cs[i]; n++; }
    sup = sup * (1.0 / n);
    V3 rv = pos - sup;
    V3 th = V3(0, 0, 1).cross(rv * (1 / rv.norm()));   // horizontal tilt vector, |th| = sin(tilt)
    tiltDeg = std::asin(std::min(1.0, th.norm())) * R2D;
    V3 om = r * omegaB; om.z = 0;
    V3 hw = r * V3(iAx_ * wheelW[0], iAx_ * wheelW[1], iAx_ * wheelW[2]); hw.z = 0;
    V3 tau = th * -fw.balKp - om * fw.balKd + hw * fw.balKh;   // wanted torque on the body (world)
    V3 u = r.tmul(tau);
    for(int k = 0; k < 3; k++) { motorCmd[k] = clampT(-u[k], p.motorTorque); brakeCmd[k] = 0; }
    fell = tiltDeg > fw.fallAngle || n >= 3;
}

void BoxSim::control(double dt) {
    quietT_ = omegaB.norm() < 0.05 && vel.norm() < 0.02 ? quietT_ + dt : 0;
    // the inputs: a stick held past the threshold starts a move (again and again while held)
    double h = heading;
    double sx = input.fwd, sy = input.side;
    double mag = std::sqrt(sx * sx + sy * sy);
    bool stop = input.stop || !input.driveOn;
    if(phase == IDLE && !stop && mag > fw.stickThreshold) {
        stickT_ += dt;
        if(stickT_ >= fw.stickHold) {
            // forward along the heading, right = -left
            double dx = sx * std::cos(h) + sy * std::sin(h), dy = sx * std::sin(h) - sy * std::cos(h);
            startTumble(dx, dy);
            stickT_ = 0;
        }
    } else stickT_ = 0;
    if(phase == IDLE && !stop && std::fabs(input.twist) > fw.stickThreshold) {
        twistT_ += dt;
        if(twistT_ >= fw.stickHold) { preK_ = -1; startTwist(sgn(input.twist)); twistT_ = 0; }
    } else twistT_ = 0;
    if(input.balance && !lastBalance_) {
        if(phase == BALANCE) phase = SPINDOWN;
        else if(phase == IDLE && contacts <= 2 && contacts > 0) { phase = BALANCE; t0_ = t; preK_ = -1; }
        else if(phase == IDLE) moveLabel = "balance: needs an edge or a corner (jumping up isn't simulated yet)";
    }
    lastBalance_ = input.balance;
    if(input.waddle && !lastWaddle_ && phase == IDLE && !stop) { phase = WADDLE; preK_ = -1; wStep_ = 0; waddleCycles = 0; t0_ = t; wYaw0_ = heading; }
    lastWaddle_ = input.waddle;
    if(stop && phase != IDLE && phase != SPINDOWN && phase != TUMBLING && phase != SETTLE) phase = SPINDOWN;
    if(phase == IDLE && preK_ >= 0 && !respinActive()) preK_ = -1;   // held long enough (or stop): down to idle

    holdIdle();
    switch(phase) {
    case IDLE:
        if(stop) moveLabel = "drive off";
        break;
    case SPINUP:
    case COAST:
        brakeCmd[k_] = 0;
        motorCmd[k_] = spinTorque(k_, target_);
        if(phase == SPINUP && std::fabs(target_ - wheelW[k_]) < 0.5) { phase = COAST; t0_ = t; }
        else if(phase == COAST && t - t0_ > fw.coastTime && othersStopped(k_)) { phase = BRAKE; t0_ = t; }
        break;
    case BRAKE:
        brakeWheel(k_);
        if(std::fabs(wheelW[k_]) < 0.3) { phase = TUMBLING; t0_ = t; tumbles++; tumbleAngle_ = 0; }
        break;
    case TUMBLING:
        tumbleAngle_ += omegaW().dot(tumbleAxis_) * dt;
        if(fw.respin && !stop && (preK_ == k_ || tumbleAngle_ * R2D >= fw.respinAngle)) {
            // past the top: spin the wheel up again the same way
            motorCmd[k_] = spinTorque(k_, target_); brakeCmd[k_] = 0;
            preK_ = k_; preW_ = target_; preT_ = t;
        } else brakeWheel(k_);
        if(settled(0.4)) { phase = IDLE; if(preK_ >= 0) preT_ = t; }
        break;
    case TWIST_SPIN:
        brakeCmd[k_] = 0;
        motorCmd[k_] = spinTorque(k_, target_);
        if(std::fabs(target_ - wheelW[k_]) < 0.5 && t - t0_ > 0.3 && othersStopped(k_)) { phase = TWIST_BRAKE; t0_ = t; }
        break;
    case TWIST_BRAKE:
        brakeWheel(k_);
        if(std::fabs(wheelW[k_]) < 0.3) { phase = SETTLE; t0_ = t; }
        break;
    case SETTLE:
        brakeWheel(k_);
        if(settled(0.5)) phase = IDLE;
        break;
    case BALANCE: {
        bool fell = false;
        balanceTorques(fell);
        moveLabel = "";
        if(fell && t - t0_ > 0.2) { phase = SPINDOWN; moveLabel = "balance lost"; }
        break;
    }
    case WADDLE: {
        // WaddleController, one cycle after the other while the button is held: rock onto an edge with the wheel
        // along the heading, yaw about that edge with the vertical wheel, land, yaw back while flat
        double sv;
        int kv = verticalAxis(sv);
        double F[2] = {std::cos(h), std::sin(h)};
        if(wStep_ == 0 && t - t0_ < dt * 1.5) {   // a new cycle: pick the wheels
            V3 pr = R().tmul(V3(F[0], F[1], 0));
            int kt = kv == 0 ? 1 : 0;
            for(int i = 0; i < 3; i++) if(i != kv && std::fabs(pr[i]) > std::fabs(pr[kt])) kt = i;
            wTilt_ = kt; wYaw_ = kv;
            wSide_ = fw.waddleAlternate && (waddleCycles & 1) ? -1 : 1;
            wTiltW_ = -sgn(pr[kt]) * wSide_ * fw.waddleTiltRpm / RPM;
            wYawW_ = sv * wSide_ * fw.waddleYawRpm / RPM;
            for(int k = 0; k < 3; k++) wBraking_[k] = false;
        }
        switch(wStep_) {
        case 0: {   // spin both up
            moveLabel = "waddle: spin up wheels";
            bool ok = true;
            for(int k: {wTilt_, wYaw_}) {
                double w = k == wTilt_ ? wTiltW_ : wYawW_;
                brakeCmd[k] = 0; motorCmd[k] = spinTorque(k, w);
                ok = ok && std::fabs(w - wheelW[k]) < 0.5;
            }
            if(ok && t - t0_ > 0.3 && othersStopped(wTilt_, wYaw_)) { wStep_ = 1; t0_ = t; }
            break;
        }
        case 1: {   // brake the tilt wheel: rock onto the edge; `delay` later the yaw wheel: yaw about it
            wBraking_[wTilt_] = true;
            if(t - t0_ >= fw.waddleDelay) wBraking_[wYaw_] = true;
            moveLabel = wBraking_[wYaw_] ? "waddle: rock onto edge + yaw about it" : "waddle: rock onto edge";
            bool fin = true;
            for(int k: {wTilt_, wYaw_}) {
                if(wBraking_[k]) brakeWheel(k);
                if(!wBraking_[k]) { brakeCmd[k] = 0; motorCmd[k] = spinTorque(k, k == wTilt_ ? wTiltW_ : wYawW_); fin = false; }
                else if(std::fabs(wheelW[k]) > 0.3) fin = false;
            }
            if(fin) { wStep_ = 2; t0_ = t; }
            break;
        }
        case 2:     // land
            brakeWheel(wTilt_); brakeWheel(wYaw_);
            moveLabel = "waddle: land";
            if(t - t0_ > 1.2 && omegaB.norm() < 0.02) {
                // yaw back while flat, by the gyro heading's error (calibrated: ~27 deg at 1200 rpm for mu 0.9;
                // the angle grows with rpm^2)
                double err = (heading - wYaw0_) * R2D;
                if(std::fabs(err) < 0.5) { wStep_ = 5; t0_ = t; break; }
                double rpm = 1200 * std::sqrt(fw.waddleGain * std::fabs(err) / 27);
                target_ = -sgn(err) * sv * std::min(rpm, 3000.0) / RPM;
                k_ = kv;
                wStep_ = 3; t0_ = t;
            }
            break;
        case 3:     // spin the vertical wheel for the yaw back
            brakeWheel(wTilt_);
            moveLabel = "waddle: yaw back (flat)";
            brakeCmd[k_] = 0; motorCmd[k_] = spinTorque(k_, target_);
            if(std::fabs(target_ - wheelW[k_]) < 0.5 && t - t0_ > 0.3) { wStep_ = 4; t0_ = t; }
            break;
        case 4:
            brakeWheel(wTilt_); brakeWheel(wYaw_);
            if(std::fabs(wheelW[k_]) < 0.3) { wStep_ = 5; t0_ = t; }
            break;
        case 5:
            moveLabel = "waddle: settle";
            brakeWheel(wTilt_); brakeWheel(wYaw_);
            if(t - t0_ > 1.0 && omegaB.norm() < 0.02) {
                waddleCycles++;
                if(input.waddle && !stop) { wStep_ = 0; t0_ = t; }
                else { phase = IDLE; moveLabel = ""; }
            }
            break;
        }
        break;
    }
    case SPINDOWN: {
        bool slow = true;
        double w0 = idleSpeed();
        for(int k = 0; k < 3; k++) {
            if(std::fabs(wheelW[k] - w0) > 2) { brakeCmd[k] = 0; motorCmd[k] = spinTorque(k, w0); slow = false; }
            else if(w0 != 0) { brakeCmd[k] = 0; motorCmd[k] = spinTorque(k, w0); }
        }
        if(slow && omegaB.norm() < 0.05) { phase = IDLE; t0_ = t; }
        break;
    }
    }
    if(phase != BALANCE) tiltDeg = 0;
    if(phase == IDLE && !stop && moveLabel[0] && t - t0_ > 3) moveLabel = "";

    // the brakes' hydraulics: dead time, then a first-order lag
    for(int k = 0; k < 3; k++) {
        double cmd = brakeCmd[k];
        int nDelay = int(p.brakeDelay / dt + 0.5);
        if(nDelay > 0) {
            brakeQueue_[k].push_back(cmd);
            while((int)brakeQueue_[k].size() > nDelay + 1) brakeQueue_[k].pop_front();
            cmd = brakeQueue_[k].front();
        } else brakeQueue_[k].clear();
        brakePress_[k] += p.brakeLag > dt ? (cmd - brakePress_[k]) * dt / p.brakeLag : cmd - brakePress_[k];
    }
}

// ---- physics

void BoxSim::physicsStep(double dt) {
    M3 r = R();
    V3 omW = r * omegaB;
    V3 F = push + V3(0, 0, -mass_ * G), T;
    double rad = p.edgeRadius;
    normalForce = 0; contacts = 0;
    for(size_t i = 0; i < sphereB_.size(); i++) {
        V3 c = pos + r * sphereB_[i];
        double gap = c.z - rad;
        if(gap >= 0) { stretch_[i] = V3(); continue; }
        V3 rc = c - V3(0, 0, rad) - pos;                 // COM to the contact point
        V3 vc = vel + omW.cross(rc);                     // the material point's velocity there
        double k = p.contactK, cd = cDamp_;
        if(i >= 8) { k *= gridScale_; cd *= gridScale_; }
        double fn = k * -gap - cd * vc.z;
        if(fn < 0) fn = 0;
        V3 vt(vc.x, vc.y, 0);
        stretch_[i] += vt * dt;
        V3 ft = stretch_[i] * -k - vt * cd;
        double fmax = p.mu * fn, fnorm = ft.norm();
        if(fnorm > fmax) {
            ft = fnorm > 1e-12 ? ft * (fmax / fnorm) : V3();
            stretch_[i] = (ft + vt * cd) * (-1 / k);
        }
        V3 f(ft.x, ft.y, fn);
        F += f; T += rc.cross(f);
        normalForce += fn;
        if(fn > 0 && i < 8) contacts++;
    }
    // wheel torques (on the wheel; the body gets the opposite)
    double tau[3];
    for(int k = 0; k < 3; k++) {
        double w = wheelW[k];
        double tm = motorCmd[k];
        double avail = p.motorTorque;
        if(tm * w > 0) avail = std::max(0.0, p.motorTorque * (1 - std::fabs(w) * RPM / p.motorNoLoad));
        tm = clampT(tm, avail);
        double tbear = -p.bearing * w;
        double cap = std::max(0.0, brakePress_[k]) * p.brakeTorque;
        // a friction clutch: whatever stops the relative motion within the step, up to its torque
        double tb = clampT(-w * iAx_ * 0.5 / dt - tm - tbear, cap);
        motorT[k] = tm; brakeT[k] = tb;
        brakeHeat += std::fabs(tb * w) * dt;
        tau[k] = tm + tbear + tb;
    }
    V3 hW(iAx_ * wheelW[0], iAx_ * wheelW[1], iAx_ * wheelW[2]);
    V3 rhs = r.tmul(T) - omegaB.cross(I_ * omegaB + hW) - V3(tau[0], tau[1], tau[2]);
    V3 omDot = Jinv_ * rhs;
    for(int k = 0; k < 3; k++) {
        wheelW[k] += (tau[k] / iAx_ - omDot[k]) * dt;
        wheelAng[k] += wheelW[k] * dt;
    }
    vel += F * (dt / mass_);
    pos += vel * dt;
    omegaB += omDot * dt;
    double om = omegaB.norm();
    if(om > 1e-12) { q = q * Quat::axisAngle(omegaB, om * dt); q.normalize(); }
    heading += (R() * omegaB).z * dt;
    if(normalForce > peakForce || t - peakT_ > 2) { peakForce = normalForce; peakT_ = t; }
}

void BoxSim::advance(double dt) {
    const double DT = 0.001;
    int n = int(dt / DT + 0.5);
    for(int i = 0; i < n; i++) {
        control(DT);
        for(int s = 0; s < 4; s++) physicsStep(DT / 4);
        t += DT;
    }
}

} // namespace boxsim
