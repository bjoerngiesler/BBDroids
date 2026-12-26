// DOSim: see DOSim.h. Line by line after reference/dosim.js; comments there explain the model in more detail.
#include "DOSim.h"
#include <algorithm>

namespace dosim {

static const double TICKS_PER_TURN = 979.2 * (97.0 / 18.0), WHEEL_CIRC_FW = 722.566;

const char* modeName(int mode) {
    static const char* names[] = {"VEL", "AUTO_POS", "OFF", "POS"};
    return mode >= 0 && mode < 4 ? names[mode] : "?";
}

// ---- LibBB LowPassFilter
void LowPassFilter::calc() {
    double al = 2 * M_PI * cutoff_ * dt_, al2 = al * al, b1 = M_SQRT2, D = al2 + 2 * al * b1 + 4;
    b0_ = al2 / D; b1_ = 2 * b0_; b2_ = b0_;
    a0_ = -(2 * al2 - 8) / D; a1_ = -(al2 - 2 * b1 * al + 4) / D;
}

double LowPassFilter::filter(double xn) {
    x_[0] = xn;
    y_[0] = a0_ * y_[1] + b0_ * x_[0] + a1_ * y_[2] + b1_ * x_[1] + b2_ * x_[2];
    y_[2] = y_[1]; y_[1] = y_[0]; x_[2] = x_[1]; x_[1] = x_[0];
    return y_[0];
}

// ---- LibBB PIDController
double PID::update(double present, double dt) {
    double err = reverse ? goal + present : goal - present;
    if(err > errDbMin && err < errDbMax) err = 0;
    errI_ += err * dt;
    if(iBounded) errI_ = std::min(iMax, std::max(iMin, errI_));
    lastErrD_ = (err - lastErr_) / dt; lastErr_ = err;
    double dF = dFilter_.filter(lastErrD_);
    lastControl_ = kp * err + ki * errI_ + kd * dF;
    lastControl_ *= gain;
    return reverse ? -(lastControl_ + offset) : lastControl_ + offset;
}

// ---- DOSim
void DOSim::reset() {
    t = 0; seq_ = 0; betaP = 0; betaReady_ = false;
    for(int i = 0; i < 3; i++) q[i] = qd[i] = 0;
    psi = psiDot = wX = wZ = distL = distR = 0;
    trail.clear(); trail.push_back({0, 0}); trailAcc_ = 0;
    input = Input();
    lPID_ = PID(); rPID_ = PID(); bal_ = PID(); pos_ = PID();
    // forward, like the firmware: error = goal - pitch, goal = the pitch at rest
    balF_ = LowPassFilter(100, 100);
    encL_ = Encoder(); encR_ = Encoder();
    relAngL_ = relAngR_ = 0; stWL_ = stWR_ = 0;
    curVel = curRot = goalVel = goalRot = 0;
    pwmL = pwmR = balOut = 0;
    mode = wantedMode(); modeKey_ = p.driveMode; msNoInput_ = 0; posZero_ = 0;
    neckGoal = headPitch = headHeading = headRoll = 0;
    headPitchAct = headHeadingAct = headRollAct = 0;
    neckTarget_ = 0; lean_ = 0;
    applyParams();
    switchDrive(mode);
    ctrlAcc_ = 0; log.clear();
}

void DOSim::applyParams() {
    for(PID* c: {&lPID_, &rPID_}) {
        c->kp = p.wheelKp; c->ki = p.wheelKi; c->kd = p.wheelKd; c->setIBounds(-p.wheelIBound, p.wheelIBound);
        c->gain = TICKS_PER_TURN / WHEEL_CIRC_FW;   // bb::Encoder controlGain() = 1/mmPerTick
    }
    bal_.kp = p.balKp; bal_.ki = p.balKi; bal_.kd = p.balKd; bal_.errDbMin = -p.balErrDeadband; bal_.errDbMax = p.balErrDeadband;
    // autoPosController_ and posController_ share input/output: one PID with the gains of the active mode
    if(mode == POS) { pos_.kp = p.posKp; pos_.ki = p.posKi; pos_.kd = p.posKd; }
    else { pos_.kp = p.autoPosKp; pos_.ki = p.autoPosKi; pos_.kd = p.autoPosKd; }
}

double DOSim::cogAboveAxle() const {
    double m = p.mw + p.mc + p.mHead;
    return (-p.mc * p.lc * cos(q[1]) + p.headMoment * cos(q[2])) / m;
}

double DOSim::lateralLimit() const { return G * (p.b / 2) / std::max(0.01, p.r + cogAboveAxle()); }

void DOSim::switchDrive(int m) {
    lPID_.reset(); lPID_.goal = 0; rPID_.reset(); rPID_.goal = 0;
    bal_.reset(); bal_.goal = p.pitchAtRest; curAcc = 0;
    pos_.reset(); pos_.goal = (encL_.posMM + encR_.posMM) / 2; posZero_ = pos_.goal;
    mode = m; applyParams();
}

void DOSim::switchAutoPos(int m) {
    if(!p.autoPosAtRest) { switchDrive(m); return; }   // firmware: every switch resets all controllers
    // auto_pos_at_rest (firmware: Position.auto_at_rest): balance and wheel speed controllers run on undisturbed;
    // the position controller starts from here
    pos_.reset(); pos_.goal = (encL_.posMM + encR_.posMM) / 2; posZero_ = pos_.goal;
    if(m == VEL) goalVel = 0;
    mode = m; applyParams();
}

// ---- firmware, called at 100 Hz
void DOSim::controlTick(double dt) {
    const Input& inp = input;
    bool idle = fabs(inp.vel) < 1e-3 && fabs(inp.rot) < 1e-3;
    if(!inp.driveOn) { if(mode != OFF) switchDrive(OFF); }
    else {
        if(mode == OFF || modeKey_ != p.driveMode) { modeKey_ = p.driveMode; switchDrive(wantedMode()); }
        bool aut = p.driveMode == SET_AUTOPOS;
        if(idle && aut) {
            msNoInput_ += dt;
            // auto_pos_at_rest: only at rest -- ramp done, wheels nearly still (firmware AUTO_POS_REST_SPEED: 20 mm/s)
            bool atRest = !p.autoPosAtRest || (curVel == 0 && curAcc == 0 && fabs((encL_.filt + encR_.filt) / 2) < 20);
            if(msNoInput_ > 0.5 && mode == VEL && atRest) switchAutoPos(AUTO_POS);
        }
        else if(!idle) { msNoInput_ = 0; if(mode == AUTO_POS) switchAutoPos(VEL); }
        if(mode == POS) pos_.goal = posZero_ + inp.vel * p.posStickRange;   // rotation is ignored in DRIVE_POS
        if(mode == VEL) {
            goalVel = std::max(-p.maxSpeed, std::min(p.maxSpeed, inp.vel * p.maxSpeed * p.speedAxisGain));
            goalRot = std::max(-p.maxSpeed, std::min(p.maxSpeed, inp.rot * p.maxSpeed * p.rotAxisGain));
        }
    }
    lean_ = inp.lean * p.neckRange;
    bal_.goal = p.pitchAtRest - p.leanHeadToBody * lean_;

    // encoders (relative wheel/chassis) and IMU, every tick (firmware mm per tick: WHEEL_CIRCUMFERENCE 722.566 mm)
    double mmPerTick = WHEEL_CIRC_FW / TICKS_PER_TURN;
    Encoder* encs[2] = {&encL_, &encR_};
    double rels[2] = {relAngL_, relAngR_};
    for(int i = 0; i < 2; i++) {
        Encoder& e = *encs[i];
        double tk = rels[i] / (2 * M_PI) * TICKS_PER_TURN;
        double ticks = p.encoderQuantize ? floor(tk) : tk;
        e.speed = (ticks - e.ticks) / dt * mmPerTick; e.ticks = ticks; e.posMM = ticks * mmPerTick;
        e.filt = e.f.filter(e.speed);
    }
    // the turn rate as the firmware's IMU gyro reports it (its dh): + = counter-clockwise seen from above, i.e. to the
    // left -- the opposite of psiDot (+ = to the right)
    double pitch = pitchDeg(), yawRate = -psiDot * R2D;

    seq_++;
    if(seq_ % 2 == 0) stepHead(pitch, yawRate);
    else stepDrive(2 * dt, pitch);
}

void DOSim::stepDrive(double dt, double pitch) {
    if(pwmOverride) {
        auto lim = [](double v) { return std::max(-255.0, std::min(255.0, v)); };
        pwmL = lim(pwmOverL); pwmR = lim(pwmOverR); return;
    }
    if(mode == OFF) { pwmL = pwmR = 0; return; }
    // Feed-forward (firmware: Balance.ff_accel, Balance.ff_speed): the lean the body takes anyway at the ramp's acceleration and speed becomes part of
    // the balance goal, so P only corrects deviations from it. controlTick() set the base goal this tick.
    // Only in velocity mode: the position controllers' small corrections would become jumps of the goal.
    if(mode == VEL) bal_.goal += p.ffAccel * curAcc / 1000 + p.ffSpeed * curVel / 1000;
    double value = bal_.update(balF_.filter(pitch), dt);
    balOut = value;
    auto ramp = [&](double cur, double goal) { return cur < goal ? std::min(goal, cur + p.accel * dt) : std::max(goal, cur - p.accel * dt); };
    if(p.jerk > 0) {
        // S-curve: the acceleration changes by at most jerk*dt per step and tapers off (sqrt(2*jerk*dv)) so that it
        // reaches 0 when the speed reaches the goal
        double dv = goalVel - curVel;
        double aDes = std::copysign(std::min(p.accel, sqrt(2 * p.jerk * fabs(dv))), dv);
        double da = p.jerk * dt;
        curAcc += std::max(-da, std::min(da, aDes - curAcc));
        double nv = curVel + curAcc * dt;
        if((goalVel - nv) * dv <= 0) { nv = goalVel; curAcc = 0; }   // arrived (or passed it by a step)
        curVel = nv;
    } else {
        double nv = ramp(curVel, goalVel);
        curAcc = (nv - curVel) / dt;
        curVel = nv;
    }
    curRot = ramp(curRot, goalRot);
    auto clamp = [&](double v) { return std::max(-p.maxSpeed, std::min(p.maxSpeed, v)); };
    lPID_.goal = clamp(curVel + curRot - value);
    rPID_.goal = clamp(curVel - curRot - value);
    auto motor = [&](double v) { v = std::max(-255.0, std::min(255.0, v)); return fabs(v) < p.motorDeadband ? 0.0 : v; };
    pwmL = motor(lPID_.update(encL_.filt, dt));
    pwmR = motor(rPID_.update(encR_.filt, dt));
    if(mode == AUTO_POS || mode == POS) {
        double g = pos_.update((encL_.posMM + encR_.posMM) / 2, dt);
        goalVel = g; goalRot = 0;
    }
}

// yawRate: degrees per second, + = to the left (the gyro's z axis, as in the firmware's stepHead)
void DOSim::stepHead(double pitch, double yawRate) {
    double speed = (encL_.filt + encR_.filt) / 2, speedSP = goalVel;
    double accelSP = speedSP - speed; if(speedSP == 0) accelSP = 0;
    double nod = p.faNeckSPAccel * accelSP + p.faNeckSpeed * speed;
    nod += speedSP < 0 ? p.faNeckSpeedSP * speedSP / 2 : p.faNeckSpeedSP * speedSP;
    nod += lean_ + p.pitchAtRest;
    double neck = nod + p.faNeckIMUPitch * pitch;
    neck = std::max(-p.neckRange, std::min(p.neckRange, neck));
    neckGoal = neck;                                     // servo degrees, + = neck backward
    neckTarget_ = -p.neckServoSign * neck / p.neckGear * D2R; // relative neck angle, + = forward
    double base = -nod + p.faHeadPitchSpeedSP * speedSP;   // neck compensation, about the headbox's axis
    headPitch = base + input.headP;
    headHeading = p.faHeadHeadingTurn * yawRate + input.headH;
    headRoll = -p.faHeadRollTurn * yawRate + input.headR;
    auto lim = [](double v, double r) { return std::max(-r, std::min(r, v)); };
    if(p.headLook) solveHeadLook(base, headHeading, input.headP, headRoll);
    // the firmware's servo ranges (Servos::setRange(), 180 +- range) clamp the goals
    headPitch = lim(headPitch, p.headPitchRange); headHeading = lim(headHeading, p.headHeadingRange);
    headRoll = lim(headRoll, p.headRollRange);
}

// Look goal -> joints. Frames as in the model (do_urdf.py: x forward, y left, z up): the headbox pitches about y by
// -headPitch, the heading turns about z by +headHeading (left), the roll turns about x by +headRoll (right side down).
// Goal: Ry(-base) Rz(heading) Ry(-nod) Rx(roll), i.e. the neck compensation, then where the head looks, then a nod
// about the head's own sideways axis and a roll about its line of sight. Solved for Ry(a) Rz(b) Rx(c); singular at a
// heading of +-90 deg, where nod and roll ask for unbounded pitch and roll angles. The heading is kept exactly; the
// nod and roll are scaled back (bisection) until pitch and roll fit their servo ranges.
namespace {
struct M3 { double m[3][3]; };
M3 mul(const M3& A, const M3& B) {
    M3 C{};
    for(int i = 0; i < 3; i++) for(int j = 0; j < 3; j++) for(int k = 0; k < 3; k++) C.m[i][j] += A.m[i][k] * B.m[k][j];
    return C;
}
M3 rx(double a) { double c = cos(a), s = sin(a); return {{{1, 0, 0}, {0, c, -s}, {0, s, c}}}; }
M3 ry(double a) { double c = cos(a), s = sin(a); return {{{c, 0, s}, {0, 1, 0}, {-s, 0, c}}}; }
M3 rz(double a) { double c = cos(a), s = sin(a); return {{{c, -s, 0}, {s, c, 0}, {0, 0, 1}}}; }
}

void DOSim::solveHeadLook(double base, double heading, double nod, double roll) {
    auto solve = [&](double share, double& P, double& H, double& R) {
        M3 g = mul(mul(ry(-base * D2R), rz(heading * D2R)), mul(ry(-nod * share * D2R), rx(roll * share * D2R)));
        double b = asin(std::max(-1.0, std::min(1.0, g.m[1][0])));
        double a = atan2(-g.m[2][0], g.m[0][0]), c = atan2(-g.m[1][2], g.m[1][1]);
        P = -a * R2D; H = b * R2D; R = c * R2D;
    };
    // Near +-90 deg heading the roll the nod needs grows like tan(heading): the roll budget fades to 0 between
    // headLookFade and 90 deg, so the joints come back to the plain heading smoothly instead of jumping at 90.
    double fade = std::max(0.0, std::min(1.0, (90 - fabs(heading)) / std::max(1e-3, 90 - p.headLookFade)));
    auto fits = [&](double P, double R) { return fabs(P) <= p.headPitchRange + 1e-6 && fabs(R) <= p.headRollRange * fade + 1e-6; };
    double P, H, R;
    solve(1, P, H, R);
    double share = 1;
    if(!fits(P, R)) {
        double lo = 0, hi = 1;
        for(int i = 0; i < 14; i++) { double m = (lo + hi) / 2; solve(m, P, H, R); (fits(P, R) ? lo : hi) = m; }
        share = lo; solve(lo, P, H, R);
    }
    headLookShare = share;
    headPitch = P; headHeading = H; headRoll = R;
}

// ---- physics
double DOSim::motorTorque(double pwm, double wRel) const {
    double w0 = p.vNoLoad / 1000 / p.r;
    double t = p.tauStall * (pwm / 255 - wRel / w0) - p.bBear * wRel;
    if(p.motorStiction > 0) t -= p.motorStiction * tanh(wRel / 0.2);   // smoothed below ~0.2 rad/s (23 mm/s)
    return t;
}

void DOSim::deriv(const double s[7], double out[7]) {
    double th = s[1], phi = s[2], xd = s[3], thd = s[4], phid = s[5], pd = s[6];
    double wl = (xd + pd * p.b / 2) / p.r + thd, wr = (xd - pd * p.b / 2) / p.r + thd;
    bool on = mode != OFF || pwmOverride;
    double tL = motorTorque(on ? pwmL : 0, wl), tR = motorTorque(on ? pwmR : 0, wr);
    double tau = tL + tR;
    // neck servo: PD on the relative angle, torque-speed limited
    double Mn = p.headMoment, In = p.headInertia + 1e-4;
    double w = 2 * M_PI * p.servoF, rel = phi + th, relD = phid + thd;
    double tN = In * (w * w * (neckTarget_ - rel) - 2 * p.servoZeta * w * relD);
    double ts = p.servoStall * p.neckGear, w0s = p.servoNoLoad * 2 * M_PI / 60 / p.neckGear;
    tN = std::max(std::max(-ts, -ts * (1 + relD / w0s)), std::min(std::min(ts, ts * (1 - relD / w0s)), tN));
    // mass matrix (arrow shape)
    double Iw = p.wheelK * p.mw * p.r * p.r;
    double c1 = cos(th), s1 = sin(th), c2 = cos(phi), s2 = sin(phi);
    double M00 = p.mw + Iw / (p.r * p.r) + p.mc + p.mHead, M01 = p.mc * p.lc * c1, M02 = Mn * c2;
    double M11 = p.Ic + p.mc * p.lc * p.lc, M22 = In;
    // rolling resistance: constant part (smoothed around v = 0, as in the BB-8 simulation) plus viscous part
    double roll = p.crr * (p.mw + p.mc + p.mHead) * G * tanh(xd / 0.02) + p.cRoll * xd;
    double Q0 = tau / p.r - roll, Q1 = tau + tN, Q2 = tN;
    // Ground inclined by betaP along the heading (rising ahead). State in slope coordinates: th (chassis, hanging)
    // and phi (neck, upright) from the slope normal; world angles th + beta and phi - beta. beta = 0: flat ground.
    double b = betaP;
    double r0 = Q0 + p.mc * p.lc * s1 * thd * thd + Mn * s2 * phid * phid - (p.mw + p.mc + p.mHead) * G * sin(b);
    double r1 = Q1 - p.mc * G * p.lc * sin(th + b);
    double r2 = Q2 + Mn * G * sin(phi - b);
    double den = M00 - M01 * M01 / M11 - M02 * M02 / M22;
    double a0 = (r0 - M01 * r1 / M11 - M02 * r2 / M22) / den;
    double a1 = (r1 - M01 * a0) / M11, a2 = (r2 - M02 * a0) / M22;
    double pdd = p.turning ? (((tL - tR) / p.r) * (p.b / 2) - p.cYaw * pd) / p.Iz : 0;
    out[0] = xd; out[1] = thd; out[2] = phid; out[3] = a0; out[4] = a1; out[5] = a2; out[6] = pdd;
}

void DOSim::advance(double dt) {
    const double h = 0.001, ctrlDt = 0.01;
    long n = lround(dt / h);
    while(n-- > 0) {
        ctrlAcc_ += h;
        if(ctrlAcc_ >= ctrlDt - 1e-9) { ctrlAcc_ -= ctrlDt; controlTick(ctrlDt); if(seq_ % 2 == 1) logSample(); }
        if(p.station) {
            // body held, no travel: each wheel half on its own, driven by its motor against bearings and rollers
            double Iw = p.wheelK * p.mw * p.r * p.r / 2;
            bool on = mode != OFF || pwmOverride;
            stWL_ += (motorTorque(on ? pwmL : 0, stWL_) - p.stationDrag * stWL_) / Iw * h;
            stWR_ += (motorTorque(on ? pwmR : 0, stWR_) - p.stationDrag * stWR_) / Iw * h;
            relAngL_ += stWL_ * h; relAngR_ += stWR_ * h;
            for(int i = 0; i < 3; i++) q[i] = qd[i] = 0;
            psiDot = 0;
            t += h;
            continue;
        }
        // Obstacle course: slope at the wheel contact along the heading. D-O has no roll plane in this model, so the
        // sideways component is ignored. When the slope changes, shift the slope-frame state so chassis and neck
        // keep their world attitude (the wheel tips about its contact point).
        if(terrain) {
            double gx, gz;
            terrain->gradientAt(wX, wZ, gx, gz);
            double nb = atan(gx) * cos(psi) + atan(gz) * sin(psi);
            if(betaReady_) { double d = nb - betaP; if(d != 0) { q[0] += p.r * d; q[1] -= d; q[2] += d; } }
            betaP = nb; betaReady_ = true;
        } else if(betaP != 0) { double d = -betaP; q[0] += p.r * d; q[1] -= d; q[2] += d; betaP = 0; }
        double s[7] = {q[0], q[1], q[2], qd[0], qd[1], qd[2], psiDot}, k1[7], k2[7], k3[7], k4[7], tmp[7];
        deriv(s, k1);
        for(int i = 0; i < 7; i++) tmp[i] = s[i] + h / 2 * k1[i];
        deriv(tmp, k2);
        for(int i = 0; i < 7; i++) tmp[i] = s[i] + h / 2 * k2[i];
        deriv(tmp, k3);
        for(int i = 0; i < 7; i++) tmp[i] = s[i] + h * k3[i];
        deriv(tmp, k4);
        double ns[7];
        for(int i = 0; i < 7; i++) ns[i] = s[i] + h / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
        // relative wheel angles for the encoders (from the state before the step, as in the original)
        relAngL_ += wheelRelL() * h; relAngR_ += wheelRelR() * h;
        for(int i = 0; i < 3; i++) { q[i] = ns[i]; qd[i] = ns[3 + i]; }
        psiDot = ns[6];
        psi += psiDot * h;
        double v = qd[0];
        distL += (v + psiDot * p.b / 2) * h; distR += (v - psiDot * p.b / 2) * h;
        wX += v * cos(psi) * h; wZ += v * sin(psi) * h;
        // head servos: first order towards the goal, speed limited (not in the browser simulation)
        auto servo = [&](double& act, double goal) {
            if(p.headServoSpeed <= 0 || p.headServoF <= 0) { act = goal; return; }
            double v = (goal - act) * 2 * M_PI * p.headServoF;
            v = std::max(-p.headServoSpeed, std::min(p.headServoSpeed, v));
            act += v * h;
        };
        servo(headPitchAct, headPitch); servo(headHeadingAct, headHeading); servo(headRollAct, headRoll);
        trailAcc_ += h;
        if(trailAcc_ >= 0.05) { trailAcc_ = 0; trail.push_back({wX, wZ}); if(trail.size() > 1200) trail.pop_front(); }
        t += h;
    }
}

void DOSim::logSample() {
    log.push_back({t, goalVel, curVel, qd[0] * 1000, (encL_.filt + encR_.filt) / 2, pitchDeg(), neckRel() * R2D, neckAbsDeg(),
                   pwmL, pwmR, goalRot / (p.b * 500) * R2D, psiDot * R2D});
    if(log.size() > 1000) log.pop_front();
}

} // namespace dosim
