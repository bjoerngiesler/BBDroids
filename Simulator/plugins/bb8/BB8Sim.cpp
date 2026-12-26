// BB8Sim: see BB8Sim.h. Line by line after reference/bb8sim.js; comments there explain the model in more detail.
#include "BB8Sim.h"
#include <algorithm>
#include <limits>

namespace bb8sim {

static const double DOME_ROLL_REDUCTION = 2.0, TICKS_PER_TURN = 4776.384;
static const double DXL_VEL = 0.229 * 6;                // Dynamixel unit -> deg/s
static const double DXL_ACC = 214.577 * 360 / 3600;     // Dynamixel unit -> deg/s^2
static const double INF = std::numeric_limits<double>::infinity();

static double sign(double v) { return v > 0 ? 1 : v < 0 ? -1 : 0; }
static double clamp(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }
static long jsRound(double v) { return (long)floor(v + 0.5); }   // Math.round

const char* stateName(int st) {
    static const char* names[] = {"OFF", "VEL", "AUTO_POS", "POS"};
    return st >= 0 && st < 4 ? names[st] : "?";
}

// ---- LibBB LowPassFilter
void LowPassFilter::calc() {
    double al = 2 * M_PI * cutoff_ * dt_, al2 = al * al, b1 = M_SQRT2, D = al2 + 2 * al * b1 + 4;
    b0_ = al2 / D; b1c_ = 2 * b0_; b2_ = b0_;
    a0_ = -(2 * al2 - 8) / D; a1_ = -(al2 - 2 * b1 * al + 4) / D;
}

double LowPassFilter::filter(double xn) {
    x_[0] = xn;
    y_[0] = a0_ * y_[1] + b0_ * x_[0] + a1_ * y_[2] + b1c_ * x_[1] + b2_ * x_[2];
    y_[2] = y_[1]; y_[1] = y_[0]; x_[2] = x_[1]; x_[1] = x_[0];
    return y_[0];
}

// ---- LibBB PIDController
double PID::update(double present, double dt) {
    double err = goal - present;
    errI += err * dt;
    if(iBounded) errI = std::min(iMax, std::max(iMin, errI));
    lastErrD_ = (err - lastErr_) / dt;
    lastErr_ = err;
    double dF = dFilter_.filter(lastErrD_);
    lastControl_ = kp * err + ki * errI + kd * dF;
    lastControl_ *= gain;
    if(cBounded) lastControl_ = std::min(cMax, std::max(cMin, lastControl_));
    return lastControl_ + offset;
}

// ---- Servo profile (Dynamixel semantics: a limit of 0 = no limit)
double ServoProfile::step(double target, double vmax, double amax, double dt) {
    if(!(vmax > 0)) vmax = INF;
    if(!(amax > 0)) amax = INF;
    if(vmax == INF && amax == INF) { vel = 0; pos = target; return pos; }
    if(amax == INF) { double e0 = target - pos, d = sign(e0) * std::min(fabs(e0), vmax * dt); vel = d / dt; pos += d; return pos; }
    double e = target - pos;
    if(e == 0 && vel == 0) return pos;
    double vdes = sign(e) * std::min(vmax, sqrt(2 * amax * fabs(e)));
    double dv = std::max(-amax * dt, std::min(amax * dt, vdes - vel));
    vel += dv;
    double np = pos + vel * dt;
    if((target - pos) * (target - np) < 0) { np = target; vel = 0; }
    pos = np;
    return pos;
}

// ---- Ground and planar dynamics
static double rollingResistance(const Params& p, double v) { return p.crr * (p.ms + p.mp + p.mh) * G * tanh(v / 0.02) + p.cRoll * v; }

static void planarAcc(const Params& p, const double q[3], const double qd[3], const double Q[3], double beta, double out[3]) {
    double mp = p.mp, l = p.l, mh = p.mh, L = p.L, ms = p.ms, R = p.R;
    double Is = 2.0 / 3 * ms * R * R, eps = 1e-4;
    double c1 = cos(q[1]), s1 = sin(q[1]), c2 = cos(q[2]), s2 = sin(q[2]);
    double M00 = ms + Is / (R * R) + mp + mh, M01 = mp * l * c1, M02 = mh * L * c2;
    double M11 = mp * l * l + eps, M22 = mh * L * L + eps;
    // Ground inclined by beta in this plane (rising towards +s), state in the slope frame
    double b = beta;
    double r0 = Q[0] + mp * l * s1 * qd[1] * qd[1] + mh * L * s2 * qd[2] * qd[2] - (ms + mp + mh) * G * sin(b);
    double r1 = Q[1] - mp * G * l * sin(q[1] + b);
    double r2 = Q[2] + mh * G * L * sin(q[2] - b);
    // M is "arrow" shaped -> solve directly
    double den = M00 - M01 * M01 / M11 - M02 * M02 / M22;
    double a0 = (r0 - M01 * r1 / M11 - M02 * r2 / M22) / den;
    out[0] = a0; out[1] = (r1 - M01 * a0) / M11; out[2] = (r2 - M02 * a0) / M22;
}

// ---- BB8Sim
void BB8Sim::reset() {
    t = 0; betaP = 0; betaR = 0; betaReady_ = false;
    for(int i = 0; i < 3; i++) pq[i] = pqd[i] = rq[i] = rqd[i] = 0;
    wX = wZ = psi = psiDot = aLat = 0;
    input = Input();
    remoteP_ = remoteR_ = annealP_ = annealR_ = annealT_ = 0;
    remPs_ = remRs_ = domeCenterP_ = domeCenterR_ = staticP_ = staticR_ = 0;
    shearP = shearR = shear = shearG = shearUse = shearPeak = 0;
    drive = PID(); bal = PID(); roll = PID();
    imuPitchF_ = LowPassFilter(p.imuFilterCutoff, 100);
    imuRollF_ = LowPassFilter(p.imuFilterCutoff, 100);
    rateF_ = LowPassFilter(p.rollRateCutoff, 104);
    encSpeedF_ = LowPassFilter(25, 100);
    encPosF_ = LowPassFilter(25, 100); encPos = 0;
    posCtl = PID(); driveState = ST_OFF; driveKey_ = -1; noInputT_ = 0; posZero_ = 0;
    encTicks_ = 0; encSpeed = 0; encSpeedFilt = 0;
    pwm = 0; speedSP = 0; tilt = 0; rate = 0; headTilt = 0;
    rollServo = ServoProfile(); domePServo = ServoProfile(); domeRServo = ServoProfile();
    rollServoGoal = 180; domePGoal = 180; domeRGoal = 180;
    applyParams();
    domeLeanShare = domeLeanTilt_ = domeLeanV_ = 0; ctrlAcc_ = 0; speedErr = 0; lastPitchCmd_ = 0; velRamped = 0; rampAcc = 0; accelCmdF = 0; retTimer_ = 0; prevRollGoal_ = 0;
    retGoalStart_ = 0; retIStart_ = 0; rollReturning = false; goalHist_.clear(); goalRamped_ = 0; rollLoad = 0; rollLoadPeak = 0;
    rollKdEff = 0; tauM_ = tauR_ = 0;
}

void BB8Sim::applyParams() {
    drive.kp = p.driveSpeedKp; drive.ki = p.driveSpeedKi; drive.kd = p.driveSpeedKd;
    // Encoder in mm: controlGain = 1/mmPerTick as in bb::Encoder
    drive.gain = TICKS_PER_TURN / (2 * M_PI * p.R * 1000);
    // Bound the I share (gain*ki*errI) to driveIBound PWM, as in the firmware
    double eiMax = p.driveSpeedKi > 0 ? p.driveIBound / (p.driveSpeedKi * drive.gain) : 0;
    drive.setIBounds(-eiMax, eiMax);
    bal.kp = p.balKp; bal.ki = p.balKi; bal.kd = p.balKd;
    roll.kp = p.rollKp; roll.ki = p.rollKi; roll.kd = 0;
    roll.setIBounds(-p.rollIMax, p.rollIMax);
    imuPitchF_.setCutoff(p.imuFilterCutoff); imuRollF_.setCutoff(p.imuFilterCutoff);
    rateF_.setCutoff(p.rollRateCutoff);
    configPos();
}

// BB8::switchDrive(): reset the speed and balance controllers and the ramp, restart the position controller at
// the present encoder position, and use the gains of the new mode.
void BB8Sim::switchDrive(int state) {
    drive.reset(); drive.goal = 0; bal.reset(); bal.offset = 0;
    velRamped = rampAcc = accelCmdF = 0; noInputT_ = 0;
    posCtl.reset(); posCtl.goal = encPos; posZero_ = encPos;
    driveState = state; configPos();
}

void BB8Sim::configPos() {
    bool aut = driveState == ST_AUTOPOS;
    PID& c = posCtl;
    c.kp = aut ? p.autoPosKp : p.posKp; c.ki = aut ? p.autoPosKi : p.posKi; c.kd = aut ? p.autoPosKd : p.posKd;
    c.setControlBounds(-p.driveSpeedMax, p.driveSpeedMax);
    if(c.ki > 0) c.setIBounds(-p.driveSpeedMax / c.ki, p.driveSpeedMax / c.ki); else c.setIUnbounded();
}

// ---- firmware, 100 Hz
void BB8Sim::controlStep(double dt) {
    const Input& inp = input;
    // IMU (Madgwick assumed ideal) and encoder
    double pitch = pitchDeg(), lean = leanDeg();
    double gyroRoll = rqd[0] / p.R * R2D;
    double mmPerTick = 2 * M_PI * p.R * 1000 / TICKS_PER_TURN;
    double relMM = relDrive() * p.R * 1000;
    double ticks = p.encoderQuantize ? floor(relMM / mmPerTick) : relMM / mmPerTick;
    encSpeed = (ticks - encTicks_) / dt * mmPerTick; encTicks_ = ticks;
    encSpeedFilt = encSpeedF_.filter(encSpeed);
    encPos = encPosF_.filter(ticks * mmPerTick);

    // slow static attitude for the head (experiment, README 6.9)
    {
        double a = std::min(1.0, dt / std::max(dt, p.domeStaticTau));
        staticP_ += (pitch - staticP_) * a;
        bool gate = fabs(roll.goal) < p.staticRollGate;
        staticR_ += ((gate ? tilt : 0) - staticR_) * a;
    }
    // drive mode (BB8::incomingControlPacket / switchDrive)
    int key = inp.driveOn ? p.driveMode : 3;
    if(key != driveKey_) { driveKey_ = key; switchDrive(key == 3 ? ST_OFF : key == MODE_POS ? ST_POS : ST_VEL); }
    if(key == MODE_AUTOPOS) {
        if(fabs(inp.vel) <= p.driveSpeedDeadband) {
            noInputT_ += dt;
            if(noInputT_ > p.autoPosDelay && driveState == ST_VEL &&
               !(p.autoPosMaxSpeed > 0 && fabs(encSpeedFilt) > p.autoPosMaxSpeed && noInputT_ < p.autoPosDelay + p.autoPosMaxWait))
                switchDrive(ST_AUTOPOS);
        } else { noInputT_ = 0; if(driveState == ST_AUTOPOS) switchDrive(ST_VEL); }
    }
    // stepDriveMotor
    double vel, aCmd = 0;
    if(driveState == ST_POS || driveState == ST_AUTOPOS) {
        if(driveState == ST_POS) posCtl.goal = posZero_ + inp.vel * p.posStickRange;
        velRamped = posCtl.update(encPos, dt);
        vel = velRamped;
    } else {
        vel = inp.vel;
        if(fabs(vel) <= p.driveSpeedDeadband) vel = 0; else vel *= p.driveSpeedMax;
        double velPrev = velRamped;
        if(p.driveAccelLimit > 0) {
            bool braking = fabs(vel) < fabs(velRamped) || vel * velRamped < 0;
            double lim = braking && p.driveDecelLimit > 0 ? p.driveDecelLimit : p.driveAccelLimit;
            if(p.leanBudget > 0 && p.balFFAccel > 0 && !braking) {   // speeding up only: braking reduces the lean
                double aMax = (p.leanBudget - p.balFFSpeed * fabs(velRamped) / 1000) / p.balFFAccel * 1000;
                lim = std::max(0.0, std::min(lim, aMax));
            }
            if(p.driveJerk > 0) {
                // S-curve: the acceleration changes by at most driveJerk*dt per step and tapers off
                // (sqrt(2*jerk*dv)) so that it reaches 0 when the speed reaches the setpoint
                double dv = vel - velRamped;
                double sg = dv > 0 ? 1 : dv < 0 ? -1 : 0;
                double aDes = sg * std::min(lim, sqrt(2 * p.driveJerk * fabs(dv)));
                double da = p.driveJerk * dt;
                rampAcc += std::max(-da, std::min(da, aDes - rampAcc));
                double nv = velRamped + rampAcc * dt;
                if((vel - nv) * dv <= 0) { nv = vel; rampAcc = 0; }   // arrived (or passed it by a step)
                velRamped = nv;
            } else {
                double m = lim * dt; velRamped += std::max(-m, std::min(m, vel - velRamped));
            }
        } else velRamped = vel;
        vel = velRamped;
        aCmd = (velRamped - velPrev) / dt / 1000;
    }
    accelCmdF += (aCmd - accelCmdF) * std::min(1.0, dt / std::max(dt, p.domeAccelTau));
    bal.offset = vel;
    speedErr = inp.driveOn ? bal.offset - encSpeedFilt : 0;
    // Dome leaning into the motion (experiment, feedforward only): a lean over the ground from the speed setpoint
    // and the (slow) encoder speed
    {
        domeLeanV_ += (encSpeedFilt - domeLeanV_) * std::min(1.0, dt / std::max(dt, p.domeLeanTau));
        domeLeanTilt_ = p.domePitchReduction * (p.domeLeanSP * bal.offset / 1000 + p.domeLeanSpeed * domeLeanV_ / 1000);
        domeLeanShare = domeLeanTilt_;
    }
    // Dome pitch compensation on the remote share of the head
    double autoP = domeLeanShare - (p.domeLeanToWeight ? domeLeanTilt_ : 0) + p.faSpeedSPToDome * bal.offset + p.faPitchToDome * p.domePitchReduction * lastPitchCmd_ + p.faAccelToDome * p.domePitchReduction * accelCmdF
                 + p.faDomeSPAccel * speedErr + p.faStaticPitchToDome * p.domePitchReduction * staticP_;
    double autoPReal = p.autoShareClamp ? std::max(-p.domePitchRange * p.domePitchReduction, std::min(p.domePitchRange * p.domePitchReduction, autoP)) : autoP;
    double domePitchMeas = ((domePServo.pos - 180) - (p.domeCompRemoteOnly ? autoPReal : 0)) / p.domePitchReduction;
    bal.goal = p.faDomePitchToWeight * domePitchMeas + p.balStaticPitch * staticP_;
    // Lean feedforward (experiment): the pendulum pitch the droid takes anyway at this acceleration and speed
    // becomes the balance goal, so the balance loop stops fighting it. Velocity mode only.
    if(driveState == ST_VEL) bal.goal += p.balFFAccel * aCmd + p.balFFSpeed * vel / 1000;
    if(!inp.driveOn) {
        pwm = 0; bal.reset(); drive.reset(); speedSP = 0;
        imuPitchF_.filter(pitch);
    } else {
        speedSP = bal.update(imuPitchF_.filter(pitch), dt);
        drive.goal = speedSP;
        pwm = std::max(-255.0, std::min(255.0, drive.update(encSpeedFilt, dt)));
        if(fabs(pwm) < 1) pwm = 0;
    }

    // stepRollMotor
    double domeRollMeas = (domeRServo.pos - 180) / DOME_ROLL_REDUCTION - p.faStaticRollToDome * staticR_;
    headTilt = p.faDomeRollToWeight * domeRollMeas;
    double g = inp.roll * p.rollAngleMax;
    goalHist_.push_back(g); if(goalHist_.size() > 600) goalHist_.erase(goalHist_.begin());
    auto past = [&](long k) { long i = std::max(0L, (long)goalHist_.size() - 1 - k); return goalHist_[i]; };
    if(p.rollShaper == 1) { long k = jsRound(p.rollShaperT / 2 / dt); g = 0.5 * g + 0.5 * past(k); }
    else if(p.rollShaper == 2) { long k = jsRound(p.rollShaperT / 2 / dt); g = 0.25 * g + 0.5 * past(k) + 0.25 * past(2 * k); }
    if(p.rollGoalRamp > 0) { double m = p.rollGoalRamp * dt; goalRamped_ += std::max(-m, std::min(m, g - goalRamped_)); g = goalRamped_; }
    else goalRamped_ = g;
    roll.goal = g;
    if(p.rollDirect) {
        tilt = roll.goal + headTilt;
        rate = rateF_.filter(gyroRoll);
    } else {
        rate = rateF_.filter(gyroRoll);
        if(fabs(roll.goal) < fabs(prevRollGoal_) - 1e-6) {
            if(retTimer_ <= 0) { retGoalStart_ = prevRollGoal_; retIStart_ = roll.errI; }
            retTimer_ = p.rollReturnWindow;
        }
        prevRollGoal_ = roll.goal;
        if(retTimer_ > 0) retTimer_ -= dt;
        bool returning = retTimer_ > 0 && fabs(roll.goal) < fabs(lean) - 0.5 && roll.goal * lean >= 0;
        roll.kp = returning && p.rollKpReturn > 0 ? p.rollKpReturn : p.rollKp;
        roll.ki = returning && p.rollKiReturn > 0 ? p.rollKiReturn : p.rollKi;
        rollReturning = returning;
        if(returning && p.rollIBleed > 0) {
            double target = fabs(retGoalStart_) > 1e-6 ? retIStart_ * roll.goal / retGoalStart_ : 0;
            roll.errI = target + (roll.errI - target) * exp(-dt / p.rollIBleed);
        }
        double v = roll.update(imuRollF_.filter(lean), dt);
        // Speed-scheduled gyro damping, as in BB8RollController (measured encoder speed)
        double vAbs = fabs(encSpeedFilt);
        rollKdEff = (p.rollKdSpeed > 0 && vAbs > p.rollKdSpeed) ? p.rollKd * p.rollKdSpeed / vAbs : p.rollKd;
        tilt = p.rollKff * roll.goal + headTilt + v - rollKdEff * rate;
    }
    if(!(p.rollInhibit && !p.rollDirect)) rollServoGoal = 180 + p.rollReduction * tilt;

    // stepDome
    lastPitchCmd_ = pitch;
    if(inp.headHeld) {
        remoteP_ = inp.headP; remoteR_ = inp.headR; annealT_ = t;
        double n = std::max(p.faDomeAnnealTime, dt) / dt;
        annealP_ = fabs(remoteP_) / n; annealR_ = fabs(remoteR_) / n;
    } else if(t > annealT_ + p.faDomeAnnealDelay) {
        auto ann = [](double v, double a) { return v > 0.5 ? std::max(0.0, v - a) : v < -0.5 ? std::min(0.0, v + a) : 0.0; };
        remoteP_ = ann(remoteP_, annealP_); remoteR_ = ann(remoteR_, annealR_);
    }
    // slew limit on the remote head share (servo deg/s)
    if(p.domeRemoteRate > 0) {
        double mP = p.domeRemoteRate * p.domePitchReduction * dt, mR = p.domeRemoteRate * DOME_ROLL_REDUCTION * dt;
        remPs_ = remPs_ + std::max(-mP, std::min(mP, remoteP_ - remPs_));
        remRs_ = remRs_ + std::max(-mR, std::min(mR, remoteR_ - remRs_));
    } else { remPs_ = remoteP_; remRs_ = remoteR_; }
    domePGoal = 180 + remPs_ + domeLeanShare + p.faSpeedSPToDome * bal.offset + p.faPitchToDome * p.domePitchReduction * pitch
              + p.faAccelToDome * p.domePitchReduction * accelCmdF + p.faDomeSPAccel * speedErr
              + p.faStaticPitchToDome * p.domePitchReduction * staticP_;
    domeRGoal = 180 + remRs_ + p.faRollSPToDome * roll.goal + p.faStaticRollToDome * DOME_ROLL_REDUCTION * staticR_;
    // Dome shear limiter: keep the dome's apparent tilt within +-domeWorldMax
    domeCenterP_ = domeCenterR_ = 0;
    if(p.domeWorldMax > 0) {
        double red = p.domePitchReduction, m = p.domeWorldMax;
        if(p.domeLeanCenter) {
            domeCenterP_ = atan(accelCmdF / G) * R2D;
            double v = encSpeedFilt / 1000, aL = v * v / p.R * sin(lean * D2R);
            domeCenterR_ = atan(aL / G) * R2D;
        }
        double relP = (domePGoal - 180) / red, worldP = relP - pitch;
        double wP = std::max(domeCenterP_ - m, std::min(domeCenterP_ + m, worldP));
        domePGoal = 180 + (wP + pitch) * red;
        double relR = (domeRGoal - 180) / DOME_ROLL_REDUCTION, worldR = relR + lean;
        double wR = std::max(domeCenterR_ - m, std::min(domeCenterR_ + m, worldR));
        domeRGoal = 180 + (wR - lean) * DOME_ROLL_REDUCTION;
    }
}

// ---- physics
// PD position control of the servo, limited by the torque-speed curve. red: servo degrees per joint degree
double BB8Sim::servoTorque(double target, double rel, double relRate, double inertia, double red) const {
    double w = 2 * M_PI * p.servoF;
    double tau = inertia * (w * w * (target - rel) - 2 * p.servoZeta * w * relRate);
    double ts = p.servoStall * red, ws = relRate * red, w0 = p.servoNoLoad * 2 * M_PI / 60;
    double hi = std::min(ts, ts * (1 - ws / w0)), lo = std::max(-ts, -ts * (1 + ws / w0));
    return std::max(lo, std::min(hi, tau));
}

void BB8Sim::forcesPitch(const double q[3], const double qd[3], double Q[3]) {
    double R = p.R;
    double wRel = qd[1] + qd[0] / R;
    double w0 = p.vNoLoad / 1000 / R;
    double u = input.driveOn ? pwm / 255 : 0;
    double tauM = p.tauStall * (u - wRel / w0) - p.bBear * wRel;
    double target = (domePServo.pos - 180) / p.domePitchReduction * D2R;
    double tauH = servoTorque(target, q[2] + q[1], qd[2] + qd[1], p.mh * p.L * p.L + 1e-3, p.domePitchReduction);
    tauM_ = tauM;
    Q[0] = tauM / R - rollingResistance(p, qd[0]); Q[1] = tauM + tauH; Q[2] = tauH;
}

void BB8Sim::forcesRoll(const double q[3], const double qd[3], double Q[3]) {
    double R = p.R;
    double tTilt = (rollServo.pos - 180) / p.rollReduction * D2R;
    double tauR = servoTorque(tTilt, q[1] + q[0] / R, qd[1] + qd[0] / R, p.mp * p.l * p.l + 1e-3, p.rollReduction);
    double tDome = (domeRServo.pos - 180) / DOME_ROLL_REDUCTION * D2R;
    double tauD = servoTorque(tDome, q[2] - q[0] / R, qd[2] - qd[0] / R, p.mh * p.L * p.L + 1e-3, DOME_ROLL_REDUCTION);
    tauR_ = tauR;
    // centrifugal force in the rotating frame (outwards = -aLat in y)
    double a = p.turning ? aLat : 0;
    // Gyroscopic: the shell spins at v/R about the axle, and the turn swings that axis around at psiDot. The torque this
    // takes (Is * v/R * psiDot = Is * aLat / R) rolls the shell outwards like the centrifugal force; as a force at the
    // shell's centre it is Is/R^2 * aLat (2/3 of the shell mass). The pendulum and dome don't spin.
    double mGyro = p.gyroscopic ? 2.0 / 3 * p.ms : 0;
    double fS = -(p.ms + p.mp + p.mh + mGyro) * a, f1 = -p.mp * a * p.l * cos(q[1]), f2 = -p.mh * a * p.L * cos(q[2]);
    Q[0] = tauR / R - tauD / R - rollingResistance(p, qd[0]) + fS; Q[1] = tauR + f1; Q[2] = tauD + f2;
}

// Tangential (shear) force the magnets must apply to the outer dome shell, both planes, in N
void BB8Sim::computeShear() {
    double m = p.domeShellMass, Lo = p.domeShellL, tauM = tauM_, tauR = tauR_;
    double Qp[3], Qr[3], ap[3], ar[3];
    forcesPitch(pq, pqd, Qp); planarAcc(p, pq, pqd, Qp, betaP, ap);
    forcesRoll(rq, rqd, Qr); planarAcc(p, rq, rqd, Qr, betaR, ar);
    double al = pq[2], ze = rq[2], aL = p.turning ? aLat : 0;
    shearP = m * (ap[0] * cos(al) + Lo * ap[2]) - m * G * sin(al - betaP);
    shearR = m * ((ar[0] + aL) * cos(ze) + Lo * ar[2]) - m * G * sin(ze - betaR);
    shear = hypot(shearP, shearR);
    shearG = shear / (m * G);
    shearUse = shearG / p.domeHoldG;
    shearPeak = std::max(shearPeak, shearUse);
    tauM_ = tauM; tauR_ = tauR;   // keep the integrator's values
}

void BB8Sim::rk4(double q[3], double qd[3], bool pitchPlane, double h, double beta) {
    auto f = [&](const double* qq, const double* vv, double* acc) {
        double Q[3];
        if(pitchPlane) forcesPitch(qq, vv, Q); else forcesRoll(qq, vv, Q);
        planarAcc(p, qq, vv, Q, beta, acc);
    };
    double k1v[3] = {qd[0], qd[1], qd[2]}, k1a[3], q2[3], v2[3], k2a[3], q3[3], v3[3], k3a[3], q4[3], v4[3], k4a[3];
    f(q, qd, k1a);
    for(int i = 0; i < 3; i++) { q2[i] = q[i] + h / 2 * k1v[i]; v2[i] = qd[i] + h / 2 * k1a[i]; }
    f(q2, v2, k2a);
    for(int i = 0; i < 3; i++) { q3[i] = q[i] + h / 2 * v2[i]; v3[i] = qd[i] + h / 2 * k2a[i]; }
    f(q3, v3, k3a);
    for(int i = 0; i < 3; i++) { q4[i] = q[i] + h * v3[i]; v4[i] = qd[i] + h * k3a[i]; }
    f(q4, v4, k4a);
    for(int i = 0; i < 3; i++) {
        q[i] += h / 6 * (k1v[i] + 2 * v2[i] + 2 * v3[i] + v4[i]);
        qd[i] += h / 6 * (k1a[i] + 2 * k2a[i] + 2 * k3a[i] + k4a[i]);
    }
}

void BB8Sim::advance(double dt) {
    const double h = 0.001, ctrlDt = 0.01;
    long n = jsRound(dt / h);
    while(n-- > 0) {
        ctrlAcc_ += h;
        if(ctrlAcc_ >= ctrlDt - 1e-9) { ctrlAcc_ -= ctrlDt; controlStep(ctrlDt); }
        // servo profiles (position goals in servo degrees, limits as in BB8::setServoParameters)
        double rr = p.bodyRollRange * p.rollReduction;
        rollServo.step(clamp(rollServoGoal, 180 - rr, 180 + rr), p.bodyRollVel * DXL_VEL, p.bodyRollAccel * DXL_ACC, h);
        domePServo.step(clamp(domePGoal, 180 - p.domePitchRange * p.domePitchReduction, 180 + p.domePitchRange * p.domePitchReduction), p.domePitchVel * DXL_VEL,
                        p.domePitchAccel > 0 ? p.domePitchAccel * DXL_ACC : 3000, h);
        domeRServo.step(clamp(domeRGoal, 180 - p.domeRollRange * DOME_ROLL_REDUCTION, 180 + p.domeRollRange * DOME_ROLL_REDUCTION), p.domeRollVel * DXL_VEL,
                        p.domeRollAccel > 0 ? p.domeRollAccel * DXL_ACC : 3000, h);
        // cornering: yaw rate from axle lean
        double v = pqd[0], rho = rq[0] / p.R;
        psiDot = p.turning ? v / p.R * sin(rho) : 0;
        aLat = v * psiDot;
        // incline (global, plus the course's local gradient), projected onto the pitch and roll planes
        {
            double tx = tan(p.inclineX * D2R), tz = tan(p.inclineY * D2R);
            if(terrain) { double gx, gz; terrain->gradientAt(wX, wZ + terrainOffsetZ, gx, gz); tx += gx; tz += gz; }
            double bx = atan(tx), by = atan(tz), c = cos(psi), sn = sin(psi);
            double nP = bx * c + by * sn, nR = -bx * sn + by * c;
            // when the slope under the droid changes, keep the world attitude continuous
            if(betaReady_) {
                double dP = nP - betaP, dR = nR - betaR, Rs = p.R;
                if(dP != 0) { pq[0] += Rs * dP; pq[1] -= dP; pq[2] += dP; }
                if(dR != 0) { rq[0] += Rs * dR; rq[1] -= dR; rq[2] += dR; }
            }
            betaP = nP; betaR = nR; betaReady_ = true;
        }
        rk4(pq, pqd, true, h, betaP);
        rk4(rq, rqd, false, h, betaR);
        computeShear();
        rollLoad = fabs(tauR_) / (p.servoStall * p.rollReduction);
        rollLoadPeak = std::max(rollLoadPeak, rollLoad);
        psi += psiDot * h;
        double vy = rqd[0], c = cos(psi), sn = sin(psi);
        wX += (v * c - vy * sn) * h; wZ += (v * sn + vy * c) * h;
        t += h;
    }
}

} // namespace bb8sim
