#include "BB8Autotune.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>

static const float MARGIN = 0.6f;       // results as a share of the limit found
static const float DT = 0.02f;
static const int ROLL_CANDS = 7;          // the step rate the caller keeps (50 Hz)

void BB8Autotune::say(const char* fmt, ...) {
  if(log_ == nullptr) return;
  char buf[200];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  log_(buf);
}

void BB8Autotune::start(Phase phase, const Params& current) {
  p_ = good_ = current; changed_ = false;
  phase_ = phase; stage_ = 0; stageT0_ = -1; tr_.active = false;
  restSum_ = 0; restN_ = 0;
  swingLimit_ = limits.swing;
  const char* names[] = {"", "DRIVE_LOOP: on the ground, about 1.5 m free in front and behind, E-stop in hand",
                         "BALANCE: on the ground, about 2 m free in front and behind, E-stop in hand",
                         "ROLL: on the ground, standing; it leans left and right",
                         "BALANCE_FF: on the ground, about 2 m free in front and behind, E-stop in hand", "", ""};
  say("Autotune %s", names[phase]);
}

BB8Autotune::Command BB8Autotune::abort(const char* why, const Sensors& s) {
  say("Autotune ABORTED: %s (t %.1f s)", why, s.t);
  setParams(good_);
  phase_ = ABORTED;
  tr_.active = false;
  return hold();
}

void BB8Autotune::finish(const char* what) { say("Autotune %s done", what); phase_ = DONE; tr_.active = false; }

BB8Autotune::Command BB8Autotune::step(const Sensors& s) {
  if(stageT0_ < 0) stageT0_ = s.t;
  switch(phase_) {
  case DRIVE_LOOP: return stepDriveLoop(s);
  case BALANCE: return stepBalance(s);
  case ROLL: return stepRoll(s);
#if BB8AUTOTUNE_FF
  case BALANCE_FF: return stepBalanceFF(s);
#endif
  default: return hold();
  }
}

// ---- trials

bool BB8Autotune::standStill(const Sensors& s, float seconds) {
  restSum_ += s.pitch; restN_++;
  rollRest_ = s.roll;
  if(s.t - stageT0_ < seconds) return false;
  rest_ = restSum_ / restN_; restSum_ = 0; restN_ = 0;
  startPos_ = s.pos; prevPitch_ = s.pitch;
  say("Rest pitch %.1f deg, roll %.1f deg", rest_, rollRest_);
  return true;
}

void BB8Autotune::beginDriveTrial(const Sensors& s, float v, float legT, float restT) {
  tr_ = Trial();
  tr_.seg[0] = {0.5f, 0, 0}; tr_.seg[1] = {legT, v, 0}; tr_.seg[2] = {restT, 0, 0};
  tr_.seg[3] = {legT, -v, 0}; tr_.seg[4] = {restT, 0, 0}; tr_.n = 5;
  tr_.t0 = tr_.segT0 = s.t; tr_.active = true; tr_.lastRamp = s.rampVel; tr_.pwmPrev = s.pwm;
  tr_.vgPrev = vGround(s); tr_.hPrev = (s.pitch + s.domePitch) * 0.017453293f;
  hp_.init(1.5f, DT);
}

void BB8Autotune::beginRollTrial(const Sensors& s, float holdT) {
  tr_ = Trial();
  tr_.seg[0] = {0.5f, 0, 0}; tr_.seg[1] = {holdT, 0, ROLL_STEP}; tr_.seg[2] = {holdT, 0, 0};
  tr_.seg[3] = {holdT, 0, -ROLL_STEP}; tr_.seg[4] = {holdT, 0, 0}; tr_.n = 5;
  tr_.t0 = tr_.segT0 = s.t; tr_.active = true; tr_.lastRamp = s.rampVel; tr_.pwmPrev = s.pwm;
  hp_.init(1.5f, DT);
}

BB8Autotune::Command BB8Autotune::runTrial(const Sensors& s, bool& done, bool& aborted) {
  done = aborted = false;
  Trial& t = tr_;
  float tt = s.t - t.t0;
  bool rollTrial = t.seg[1].roll != 0;

  // aborts
  float dist = fabsf(s.pos - startPos_);
  if(fabsf(s.pitch - rest_) > limits.abortPitch || fabsf(s.roll) > limits.abortRoll ||
     dist > (rollTrial ? limits.abortDistance / 3 : limits.abortDistance)) {
    say("Limit: pitch %.1f deg from rest, roll %.1f deg, %.0f mm from the start", s.pitch - rest_, s.roll, s.pos - startPos_);
    aborted = true;
    return hold();
  }

  // segment changes
  while(t.cur < t.n && s.t - t.segT0 >= t.seg[t.cur].dur) {
    if(t.cur == 1 && !rollTrial && t.seg[1].vel != 0 && t.folN > 0) t.follow = t.folSum / t.folN / t.seg[1].vel;
    if(rollTrial && t.cur >= 1) {   // a roll step's hold ends
      float d = t.seg[t.cur].roll - t.stepFrom;
      if(d != 0) {
        t.over = fmaxf(t.over, t.stepPeak / fabsf(d));
        t.settle = fmaxf(t.settle, t.stepLast);
        if(fabsf(s.roll - t.seg[t.cur].roll) > 0.1f * fabsf(d)) t.unsettled = true;
      }
    }
    t.segT0 += t.seg[t.cur].dur;
    if(t.cur >= 1) t.stepFrom = t.seg[t.cur].roll;
    t.cur++;
    t.stepPeak = 0; t.stepLast = 0;
  }
  if(t.cur >= t.n) { done = true; t.active = false; return hold(); }
  const Segment& g = t.seg[t.cur];
  float inSeg = s.t - t.segT0;

  if(rollTrial) {
    if(t.cur >= 1) {
      float d = g.roll - t.stepFrom, err = s.roll - g.roll;
      if(d != 0) {
        t.stepPeak = fmaxf(t.stepPeak, err * (d > 0 ? 1 : -1));
        if(fabsf(err) > 0.1f * fabsf(d)) t.stepLast = inSeg;
      }
      if(inSeg > g.dur - 0.8f) { t.resSum += err * err; t.resN++; }
    }
    t.load = fmaxf(t.load, s.rollLoad);
  } else {
    // ramp state: a ramp ends when the ramped setpoint stops moving
    bool moving = fabsf(s.rampVel - t.lastRamp) > 0.5f;
    t.lastRamp = s.rampVel;
    if(moving) {
      t.lastMove = tt;
      if(t.inWindow) { t.swing = fmaxf(t.swing, t.wMax - t.wMin); t.inWindow = false; }
    } else if(t.rampMoving) {
      t.rampStill = tt;   // just ended
    }
    t.rampMoving = moving;
    if(!moving && t.rampStill > 0) {
      float since = tt - t.rampStill;
      if(since >= 0.3f && since <= 1.3f) {
        if(!t.inWindow) { t.inWindow = true; t.wMin = t.wMax = s.pitch; }
        t.wMin = fminf(t.wMin, s.pitch); t.wMax = fmaxf(t.wMax, s.pitch);
      } else if(since > 1.3f && t.inWindow) {
        t.swing = fmaxf(t.swing, t.wMax - t.wMin); t.inWindow = false;
      }
    }
    if(t.cur == 1 && g.vel != 0) {   // first leg: acceleration reached
      float share = vGround(s) / g.vel;   // over the ground: the encoder turns with the pendulum, which leans while accelerating
      if(t.c20 < 0 && share >= 0.2f) t.c20 = inSeg;
      if(t.c60 < 0 && share >= 0.6f) t.c60 = inSeg;
      if(inSeg >= g.dur - 0.5f) { t.folSum += s.speed; t.folN++; }
    }
#if BB8AUTOTUNE_FF
    {   // dome magnet load estimate, in g: (a * cos h + L * h'')/g - sin h; a over the ground, 10 Hz low-passes
      const float KF = 0.715f;   // 1 - exp(-2 pi 10 Hz DT)
      float vg = vGround(s), h = (s.pitch + s.domePitch) * 0.017453293f;
      t.aF += ((vg - t.vgPrev) / DT / 1000 - t.aF) * KF; t.vgPrev = vg;
      t.hdF += ((h - t.hPrev) / DT - t.hdF) * KF; t.hPrev = h;
      t.hddF += ((t.hdF - t.hdPrev) / DT - t.hddF) * KF; t.hdPrev = t.hdF;
      if(++t.domeN > 5) t.domeLoad = fmaxf(t.domeLoad, fabsf((t.aF * cosf(h) + domeL_ / 1000 * t.hddF) / 9.81f - sinf(h)));
    }
#endif
    float hf = hp_.f(s.pitch);
    if(tt - t.lastMove > 0.5f && tt > 1.0f) {   // the speed should be steady
      float dp = s.pwm - t.pwmPrev;
      t.dPwmSum += dp * dp; t.dPwmN++;
      t.hfSum += hf * hf; t.hfN++;
      if(s.pwm * t.pwmPrev < 0 && fabsf(s.pwm) >= limits.flipMin && fabsf(t.pwmPrev) >= limits.flipMin) t.flips++;
      t.steadyT += DT;
    }
    t.lean = fmaxf(t.lean, fabsf(s.pitch - rest_));
    t.pwmPrev = s.pwm;
  }
  Command c; c.vel = g.vel; c.rollGoal = g.roll;
  return c;
}

bool BB8Autotune::driveCalm() const {
  float noise = tr_.dPwmN ? sqrtf(tr_.dPwmSum / tr_.dPwmN) : 0, hf = tr_.hfN ? sqrtf(tr_.hfSum / tr_.hfN) : 0;
  float flips = tr_.steadyT > 0 ? tr_.flips / tr_.steadyT : 0;
  return noise <= limits.pwmNoise && flips <= limits.flips && hf <= limits.rocking;
}

void BB8Autotune::setBaseline() {
  swingLimit_ = fmaxf(limits.swing, limits.swingGrowth * tr_.swing);
  say("Swing limit for the ki search: %.1f deg", swingLimit_);
}

bool BB8Autotune::rollOK() const {
  float res = tr_.resN ? sqrtf(tr_.resSum / tr_.resN) : 0;
  return !tr_.unsettled && tr_.over <= limits.rollOvershoot && tr_.load <= limits.rollLoad && res <= limits.rollResidual;
}

float BB8Autotune::balScore() const {
  float noise = tr_.dPwmN ? sqrtf(tr_.dPwmSum / tr_.dPwmN) : 0, hf = tr_.hfN ? sqrtf(tr_.hfSum / tr_.hfN) : 0;
  float flips = tr_.steadyT > 0 ? tr_.flips / tr_.steadyT : 0;
  float pen = over(noise, limits.pwmNoise) + over(flips, limits.flips) + over(hf, limits.rocking) + over(tr_.lean, limits.lean) +
              (tr_.follow < limits.follow ? (limits.follow - tr_.follow) / limits.follow : 0);
  return tr_.swing + 50 * pen;
}

float BB8Autotune::rollScore() const {
  float res = tr_.resN ? sqrtf(tr_.resSum / tr_.resN) : 0;
  float pen = over(tr_.over, limits.rollOvershoot) + over(tr_.load, limits.rollLoad) + over(res, limits.rollResidual) +
              (tr_.unsettled ? 1 : 0);
  return tr_.settle + 5 * pen;
}

// ---- DRIVE_LOOP: drive speed kp up to chatter, then ki up to rocking

BB8Autotune::Command BB8Autotune::stepDriveLoop(const Sensors& s) {
  bool done, aborted;
  switch(stage_) {
  case 0:
    if(!standStill(s, 1.5f)) return hold();
    kpTrial_ = p_.driveKp; kiTrial_ = p_.driveKi; kpSearch_ = true; round_ = 0; stage_ = 1;
    return hold();
  case 1: {
    Params np = p_; np.driveKp = kpTrial_; np.driveKi = kiTrial_; setParams(np);
    beginDriveTrial(s, DRIVE_V, 2.0f, 2.0f);
    stage_ = 2;
  }
  // fall through
  case 2: {
    Command c = runTrial(s, done, aborted);
    if(aborted) return abort("pitch, distance or roll beyond the limit", s);
    if(!done) return c;
    float noise = tr_.dPwmN ? sqrtf(tr_.dPwmSum / tr_.dPwmN) : 0, hf = tr_.hfN ? sqrtf(tr_.hfSum / tr_.hfN) : 0;
    float flips = tr_.steadyT > 0 ? tr_.flips / tr_.steadyT : 0;
    // kp: chatter (and rocking); ki (kp fixed now): rocking, and swing against the first trial with the new kp
    if(kiFirst_) { setBaseline(); kiFirst_ = false; }
    bool calm = kpSearch_ ? driveCalm() : (hf <= limits.rocking && tr_.swing <= swingLimit_);
    say("Drive kp %.3f ki %.3f: PWM noise %.1f, %.1f sign changes/s, rocking %.2f deg rms, swing %.1f deg, lean %.1f deg -> %s",
        kpTrial_, kiTrial_, noise, flips, hf, tr_.swing, tr_.lean, calm ? "calm" : "LIMIT");
    if(calm) good_ = p_;
    if(kpSearch_) {
      if(calm && ++round_ < 12) { kpTrial_ *= 1.3f; stage_ = 1; return hold(); }
      kpTrial_ = calm ? kpTrial_ : kpTrial_ * MARGIN;
      if(!calm && kpTrial_ < good_.driveKp * 0.5f) kpTrial_ = good_.driveKp * 0.5f;
      say("Drive kp: %.3f", kpTrial_);
      kpSearch_ = false; kiFirst_ = true; round_ = 0; stage_ = 1;
      Params np = good_; np.driveKp = kpTrial_; good_ = np;
      return hold();
    }
    if(calm && ++round_ < 12) { kiTrial_ *= 1.3f; stage_ = 1; return hold(); }
    Params np = good_; np.driveKp = kpTrial_; np.driveKi = calm ? kiTrial_ : kiTrial_ * MARGIN;
    setParams(np); good_ = np;
    say("Drive result: kp %.3f, ki %.3f", np.driveKp, np.driveKi);
    finish("DRIVE_LOOP");
    return hold();
  }
  }
  return hold();
}

// ---- BALANCE: coordinate search over balance kp / kd at the present ramp

BB8Autotune::Command BB8Autotune::stepBalance(const Sensors& s) {
  bool done, aborted;
  switch(stage_) {
  case 0:
    if(!standStill(s, 1.5f)) return hold();
    balBest_ = p_; balBestScore_ = 1e9f; balBestOK_ = false; round_ = 0; balCand_ = -1; balHavePrev_ = false; stage_ = 1;
    return hold();
  case 1: {   // the next candidate (-1: the present values, which also set the limits)
    Params np = balBest_;
    switch(balCand_) {
    case 0: np.balKp *= 1.2f; break;
    case 1: np.balKp /= 1.2f; break;
    case 2: np.balKd += 0.2f; break;
    case 3: if(np.balKd < 0.2f) np.balKd = 0; else np.balKd -= 0.2f; break;
    default: break;
    }
    if(balCand_ >= 0 && ((balHavePrev_ && sameBal(np, balPrevBase_)) || sameBal(np, balBest_))) {   // tested already
      if(++balCand_ >= 4) return balRoundDone();
      return hold();
    }
    setParams(np);
    beginDriveTrial(s, BALANCE_V, 2.0f, 2.5f);
    stage_ = 2;
  }
  // fall through
  case 2: {
    Command c = runTrial(s, done, aborted);
    if(aborted) return abort("pitch, distance or roll beyond the limit", s);
    if(!done) return c;
    float noise = tr_.dPwmN ? sqrtf(tr_.dPwmSum / tr_.dPwmN) : 0, hf = tr_.hfN ? sqrtf(tr_.hfSum / tr_.hfN) : 0;
    bool ok = driveCalm() && tr_.lean <= limits.lean && tr_.follow >= limits.follow;
    float score = balScore();
    say("Balance kp %.1f kd %.2f: swing %.1f deg, lean %.1f deg, reaches %.0f mm/s^2 and %.0f %% of the speed, rocking %.2f, "
        "PWM noise %.1f -> %s", p_.balKp, p_.balKd, tr_.swing, tr_.lean, tr_.reached(), tr_.follow * 100, hf, noise,
        ok ? "ok" : "outside the limits");
    if(balCand_ < 0) {
      balBestScore_ = score; balBestOK_ = ok; if(ok) good_ = p_;
      balRoundBest_ = balBest_; balRoundScore_ = balBestScore_; balRoundOK_ = ok; balCand_ = 0; stage_ = 1;
      return hold();
    }
    if(better(ok, score, balRoundOK_, balRoundScore_)) { balRoundScore_ = score; balRoundBest_ = p_; balRoundOK_ = ok; }
    if(++balCand_ < 4) { stage_ = 1; return hold(); }
    return balRoundDone();
  }
  }
  return hold();
}

BB8Autotune::Command BB8Autotune::balRoundDone() {
  if((balRoundOK_ && !balBestOK_) || (balRoundOK_ == balBestOK_ && balRoundScore_ < balBestScore_ * 0.97f)) {
    balPrevBase_ = balBest_; balHavePrev_ = true;
    balBest_ = balRoundBest_; balBestScore_ = balRoundScore_; balBestOK_ = balRoundOK_;
    if(balBestOK_) good_ = balBest_;
    if(++round_ < 12) { balRoundBest_ = balBest_; balRoundScore_ = balBestScore_; balRoundOK_ = balBestOK_; balCand_ = 0; stage_ = 1; return hold(); }
  }
  setParams(good_);
  if(!balBestOK_) say("Balance: nothing found within the limits (best kp %.1f kd %.2f), values unchanged", balBest_.balKp, balBest_.balKd);
  else say("Balance result: kp %.1f, kd %.2f (swing %.1f deg at %.0f %% of the speed or more; ramp unchanged: accel %.0f, decel %.0f)",
           good_.balKp, good_.balKd, balBestScore_, limits.follow * 100, good_.accel, good_.decel);
  finish("BALANCE");
  return hold();
}

// ---- ROLL: standing roll steps, coordinate search over kp / ki / kd

BB8Autotune::Command BB8Autotune::stepRoll(const Sensors& s) {
  bool done, aborted;
  const float HOLD = 2.5f;
  switch(stage_) {
  case 0:
    if(!standStill(s, 1.5f)) return hold();
    rollBest_ = p_; rollBestScore_ = 1e9f; rollBestOK_ = false; round_ = 0; rollCand_ = -1; rollHavePrev_ = false; stage_ = 1;
    return hold();
  case 1: {   // the next candidate (-1: the present values)
    Params np = rollBest_;
    switch(rollCand_) {
    case 0: np.rollKp *= 1.25f; break;
    case 1: np.rollKp /= 1.25f; break;
    case 2: np.rollKi = np.rollKi > 0 ? np.rollKi * 1.5f : 0.1f; break;
    case 3: np.rollKi /= 1.5f; break;
    case 4: np.rollKd += 0.1f; break;
    case 5: if(np.rollKd < 0.1f) { rollCand_++; return hold(); } np.rollKd -= 0.1f; break;
    case 6: np.rollKp *= 0.6f; np.rollKi *= 0.6f; np.rollKd *= 0.6f; break;   // all softer: the way out of an oscillation
    default: break;
    }
    if(rollCand_ >= 0 && rollHavePrev_ && same(np, rollPrevBase_)) {   // tested in the round before
      if(++rollCand_ >= ROLL_CANDS) return rollRoundDone();
      return hold();
    }
    setParams(np);
    beginRollTrial(s, HOLD);
    stage_ = 2;
  }
  // fall through
  case 2: {
    Command c = runTrial(s, done, aborted);
    if(aborted) return abort("pitch, distance or roll beyond the limit", s);
    if(!done) return c;
    float res = tr_.resN ? sqrtf(tr_.resSum / tr_.resN) : 0;
    bool ok = rollOK();
    say("Roll kp %.2f ki %.2f kd %.2f: settles %.2f s%s, overshoot %.0f %%, residual %.2f deg, load %.0f %% -> %s",
        p_.rollKp, p_.rollKi, p_.rollKd, tr_.settle, tr_.unsettled ? " (not settled)" : "", tr_.over * 100, res, tr_.load * 100, ok ? "ok" : "no");
    float score = rollScore();
    if(rollCand_ < 0) {
      rollBestScore_ = score; rollBestOK_ = ok; if(ok) good_ = p_;
      rollRoundBest_ = rollBest_; rollRoundScore_ = rollBestScore_; rollRoundOK_ = ok; rollCand_ = 0; stage_ = 1;
      return hold();
    }
    if(better(ok, score, rollRoundOK_, rollRoundScore_)) { rollRoundScore_ = score; rollRoundBest_ = p_; rollRoundOK_ = ok; }
    if(++rollCand_ < ROLL_CANDS) { stage_ = 1; return hold(); }
    return rollRoundDone();
  }
  }
  return hold();
}

BB8Autotune::Command BB8Autotune::rollRoundDone() {
  // take the round's best if it is clearly better, and search around it
  if((rollRoundOK_ && !rollBestOK_) || (rollRoundOK_ == rollBestOK_ && rollRoundScore_ < rollBestScore_ * 0.97f)) {
    rollPrevBase_ = rollBest_; rollHavePrev_ = true;
    rollBest_ = rollRoundBest_; rollBestScore_ = rollRoundScore_; rollBestOK_ = rollRoundOK_;
    if(rollBestOK_) good_ = rollBest_;
    if(++round_ < 12) { rollRoundBest_ = rollBest_; rollRoundScore_ = rollBestScore_; rollRoundOK_ = rollBestOK_; rollCand_ = 0; stage_ = 1; return hold(); }
  }
  setParams(good_);
  if(!rollBestOK_) say("Roll: nothing found within the limits (best kp %.2f ki %.2f kd %.2f), values unchanged",
                       rollBest_.rollKp, rollBest_.rollKi, rollBest_.rollKd);
  else say("Roll result: kp %.2f, ki %.2f, kd %.2f (settles %.2f s)", good_.rollKp, good_.rollKi, good_.rollKd, rollBestScore_);
  finish("ROLL");
  return hold();
}

#if BB8AUTOTUNE_FF
// ---- BALANCE_FF: lean fit, then ramp levels with the feedforward, balance kp / kd and jerk at each

static const float FF_LEVELS[] = {800, 1200, 1600, 2000, 2500, 3000};   // mm/s^2
static const int FF_NUM_LEVELS = sizeof(FF_LEVELS) / sizeof(FF_LEVELS[0]);
static const float FF_JERK_PER_ACCEL = 4;   // 1/s, the S-curve to start from: 0.25 s to full acceleration

BB8Autotune::Command BB8Autotune::stepBalanceFF(const Sensors& s) {
  bool done, aborted;
  switch(stage_) {
  case 0:
    if(!standStill(s, 1.5f)) return hold();
    stage_ = 1;
    return hold();
  case 1: {   // the fit: a constant ramp of 500 mm/s^2 both ways, no S-curve, no feedforward
    Params np = p_; np.accel = np.decel = 500; np.jerk = 0; np.ffAccel = np.ffSpeed = 0; setParams(np);
    sAA_ = sAV_ = sVV_ = sAY_ = sVY_ = 0; fitAF_ = 0; fitPrevOK_ = false; phaseKind_ = 0; phaseStart_ = 0;
    beginDriveTrial(s, BALANCE_V, 2.0f, 2.5f);
    stage_ = 2;
  }
  // fall through
  case 2: {
    Command c = runTrial(s, done, aborted);
    if(aborted) return abort("pitch, distance or roll beyond the limit", s);
    // Speed and acceleration over the ground (the encoder turns with the pendulum); acceleration ~3 Hz low-pass.
    // Only from 0.3 s into each ramp or cruise: the lean needs that long to follow.
    float vg = vGround(s) / 1000;
    if(fitPrevOK_) fitAF_ += ((vg - fitVPrev_) / DT - fitAF_) * 0.3f;
    fitVPrev_ = vg; fitPrevOK_ = true;
    int kind = fabsf(s.rampAcc) > 1.0f ? 2 : (fabsf(s.rampVel) > 0.9f * BALANCE_V ? 1 : 0);
    float tt = s.t - tr_.t0;
    if(kind != phaseKind_) { phaseKind_ = kind; phaseStart_ = tt; }
    if(kind != 0 && tt - phaseStart_ > 0.3f) {
      float y = s.pitch - rest_, a = fitAF_;
      sAA_ += a * a; sAV_ += a * vg; sVV_ += vg * vg; sAY_ += a * y; sVY_ += vg * y;
    }
    if(!done) return c;
    float det = sAA_ * sVV_ - sAV_ * sAV_;
    if(sAA_ < 1e-3f || sVV_ < 1e-3f || fabsf(det) < 1e-6f) return abort("lean fit: not enough driving", s);
    float ka = (sAY_ * sVV_ - sVY_ * sAV_) / det, kv = (sVY_ * sAA_ - sAY_ * sAV_) / det;
    say("Lean fit: %.1f deg per m/s^2, %.1f deg per m/s", ka, kv);
    ffBest_ = good_; ffBest_.ffAccel = ka; ffBest_.ffSpeed = kv;
    ffBest_.jerk = FF_JERK_PER_ACCEL * FF_LEVELS[0];
    ffLevel_ = 0; ffCand_ = 0; ffLevelFound_ = false;
    stage_ = 3;
    return hold();
  }
  case 3: {   // the next candidate at this level
    Params np = ffBest_;
    float jr = ffBest_.accel > 0 && ffBest_.jerk > 0 ? ffBest_.jerk / ffBest_.accel : FF_JERK_PER_ACCEL;
    np.accel = np.decel = FF_LEVELS[ffLevel_];
    switch(ffCand_) {
    case 1: np.balKp *= 1.25f; break;
    case 2: np.balKp /= 1.25f; break;
    case 3: np.balKd += 0.2f; break;
    case 4: if(np.balKd < 0.2f) { ffCand_++; return hold(); } np.balKd -= 0.2f; break;
    case 5: jr *= 1.5f; break;
    case 6: jr /= 1.5f; break;
    default: break;
    }
    np.jerk = jr * np.accel;
    setParams(np);
    beginDriveTrial(s, BALANCE_V, 2.0f, 2.5f);
    stage_ = 4;
  }
  // fall through
  case 4: {
    Command c = runTrial(s, done, aborted);
    if(aborted) return abort("pitch, distance or roll beyond the limit", s);
    if(!done) return c;
    float hf = tr_.hfN ? sqrtf(tr_.hfSum / tr_.hfN) : 0, reached = tr_.reached();
    bool ok = driveCalm() && tr_.lean <= limits.leanFF && tr_.follow >= limits.follow && tr_.domeLoad <= limits.domeLoad;
    say("accel %4.0f jerk %5.0f bal kp %.1f kd %.2f: reaches %.0f mm/s^2, swing %.1f deg, lean %.1f deg, %.0f %% of the speed, "
        "dome load %.2f g, rocking %.2f -> %s", p_.accel, p_.jerk, p_.balKp, p_.balKd, reached, tr_.swing, tr_.lean,
        tr_.follow * 100, tr_.domeLoad, hf, ok ? "ok" : "no");
    if(ok && (!ffLevelFound_ || tr_.swing < ffBestSwing_)) {
      ffLevelFound_ = true; ffBestSwing_ = tr_.swing; ffLevelBest_ = p_; ffLevelReached_ = reached;
    }
    if(++ffCand_ < 7) { stage_ = 3; return hold(); }
    // level done: on while some candidate is within the limits and the droid follows the ramp
    bool follows = ffLevelFound_ && ffLevelReached_ >= limits.rampFollow * FF_LEVELS[ffLevel_];
    if(follows) { ffBest_ = ffLevelBest_; good_ = ffLevelBest_; }
    if(!follows || ffLevel_ + 1 >= FF_NUM_LEVELS) {
      if(!ffLevelFound_) say("accel %.0f: no candidate within the limits", FF_LEVELS[ffLevel_]);
      else if(!follows) say("accel %.0f: reaches only %.0f mm/s^2, behind the ramp", FF_LEVELS[ffLevel_], ffLevelReached_);
      setParams(good_);
      if(ffLevel_ == 0 && !follows) say("Balance with feedforward: nothing within the limits, values unchanged");
      else say("Balance with feedforward result: accel %.0f, jerk %.0f, kp %.1f, kd %.2f, feedforward %.1f deg per m/s^2, %.1f deg per m/s",
               good_.accel, good_.jerk, good_.balKp, good_.balKd, good_.ffAccel, good_.ffSpeed);
      finish("BALANCE_FF");
      return hold();
    }
    ffLevel_++; ffCand_ = 0; ffLevelFound_ = false;
    stage_ = 3;
    return hold();
  }
  }
  return hold();
}
#endif // BB8AUTOTUNE_FF
