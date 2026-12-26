#include "DOAutotune.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>

static const float DT = 0.02f;            // s, the drive rate
static const float START_SPEED = 20.0f;   // mm/s: the wheel turns
static const float RELAY_SPEED = 400.0f;  // mm/s, centre of the relay test
static const float RELAY_PWM = 30.0f;     // relay amplitude
static const float KI_STEP = 1.25f;       // wheel ki grows by this per ground trial
static const float KI_MAX = 6.0f;
static const float KP_STEP = 1.3f;        // wheel kp grows by this per ground trial
static const float KP_MAX = 0.5f;
static const float KP_MARGIN = 0.6f;      // result: this share of the kp that chattered
static const float KI_MARGIN = 0.6f;      // result: this share of the ki that rocked
static const float WHEEL_V = 300.0f;      // mm/s, ground manoeuvre for the wheel ki
static const float BAL_V = 400.0f;        // mm/s, ground manoeuvre for the balance
static const float LEVELS[] = {600, 800, 1000, 1300, 1600, 2000, 2500};   // mm/s^2
static const int NUM_LEVELS = sizeof(LEVELS) / sizeof(LEVELS[0]);
static const float JERK_PER_ACCEL = 4.0f; // jerk = 4 * accel: full acceleration after 0.25 s

void DOAutotune::say(const char* fmt, ...) {
  if(log_ == nullptr) return;
  char buf[160];
  va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof(buf), fmt, ap); va_end(ap);
  log_(buf);
}

void DOAutotune::start(Phase phase, const Params& current) {
  phase_ = phase; stage_ = 0; stageT0_ = -1;
  p_ = good_ = current; changed_ = false;
  if(phase == STATION) say("Autotune STATION: the droid must sit in its station, wheels free!");
  if(phase == GROUND_WHEELS) say("Autotune GROUND_WHEELS: on the ground, about 1 m free around it, E-stop in hand");
  if(phase == BALANCE) say("Autotune BALANCE: on the ground, about 1.5 m free around it, E-stop in hand");
}

DOAutotune::Command DOAutotune::abort(const char* why, const Sensors& s) {
  say("Autotune ABORTED: %s (t %.1f s)", why, s.t);
  setParams(good_);
  phase_ = ABORTED;
  return phaseUsesDrive_ ? drive(0) : pwm(0, 0);
}

void DOAutotune::finish(const char* what) { say("Autotune %s done", what); phase_ = DONE; }

DOAutotune::Command DOAutotune::step(const Sensors& s) {
  if(stageT0_ < 0) stageT0_ = s.t;
  switch(phase_) {
  case STATION: phaseUsesDrive_ = false; return stepStation(s);
  case GROUND_WHEELS: phaseUsesDrive_ = true; return stepGroundWheels(s);
  case BALANCE: phaseUsesDrive_ = true; return stepBalance(s);
  case ABORTED: case DONE: case IDLE: default: return phaseUsesDrive_ ? drive(0) : pwm(0, 0);
  }
}

// ======== STATION

DOAutotune::Command DOAutotune::stepStation(const Sensors& s) {
  const float v[2] = {s.velL, s.velR};
  switch(stage_) {
  case 0:   // settle
    pitch0_ = s.pitch;
    if(since(s) > 0.3f) { next(s); maxDev_ = 0; vSumL_ = vSumR_ = 0; vN_ = 0; }
    return pwm(0, 0);
  case 1:   // station check: a short pulse must turn the wheels and must not move the body
    maxDev_ = fmaxf(maxDev_, fabsf(s.pitch - pitch0_));
    if(maxDev_ > 2.0f) return abort("the body moved: not in the station?", s);
    if(since(s) > 0.25f) { vSumL_ += s.velL; vSumR_ += s.velR; vN_++; }
    if(since(s) > 0.4f) {
      float l = vSumL_ / vN_, r = vSumR_ / vN_;
      if(fabsf(l) < 30 || fabsf(r) < 30) return abort("a wheel doesn't turn: blocked, or motor not connected?", s);
      if(l < 0 || r < 0) return abort("a wheel turns backwards: motor or encoder reversed", s);
      say("Station check OK: body still (%.1f deg), wheels %.0f / %.0f mm/s at PWM 60", maxDev_, l, r);
      next(s);
    }
    return pwm(60, 60);
  case 2: case 4: case 6:   // pause
    if(since(s) > 0.8f) { next(s); dbPwm_[0] = dbPwm_[1] = 0; dbDone_[0] = dbDone_[1] = false; }
    return pwm(0, 0);
  case 3: case 5: {         // deadband: raise the PWM slowly until each wheel starts
    float sign = stage_ == 3 ? 1.0f : -1.0f;
    for(int i = 0; i < 2; i++) {
      if(dbDone_[i]) continue;
      if(fabsf(v[i]) > START_SPEED) { dbDone_[i] = true; db_[(stage_ == 3 ? 0 : 2) + i] = dbPwm_[i]; }
      else dbPwm_[i] += 0.5f;
      if(dbPwm_[i] > 150) return abort("a wheel doesn't start below PWM 150", s);
    }
    if(dbDone_[0] && dbDone_[1]) next(s);
    return pwm(dbDone_[0] ? 0 : sign * dbPwm_[0], dbDone_[1] ? 0 : sign * dbPwm_[1]);
  }
  case 7: case 8: {         // gain: PWM 120, then 200, each 1.5 s; mean speed over the last 0.5 s
    float u = stage_ == 7 ? 120 : 200;
    if(since(s) < DT / 2) { vSumL_ = vSumR_ = 0; vN_ = 0; }
    if(since(s) > 1.0f) { vSumL_ += s.velL; vSumR_ += s.velR; vN_++; }
    if(since(s) > 1.5f) {
      float* dst = stage_ == 7 ? v120_ : v200_;
      dst[0] = vSumL_ / vN_; dst[1] = vSumR_ / vN_;
      next(s);
    }
    return pwm(u, u);
  }
  case 9:
    if(since(s) > 1.5f) {
      for(int i = 0; i < 2; i++) {
        float k = (v200_[i] - v120_[i]) / 80.0f;           // mm/s per PWM
        if(k <= 0.5f) return abort("motor gain implausible (speed hardly grows with PWM)", s);
        u0_[i] = 120 + (RELAY_SPEED - v120_[i]) / k;       // PWM that gives the relay speed
        above_[i] = false; lastUp_[i] = -1; cMax_[i] = -1e9f; cMin_[i] = 1e9f; perSum_[i] = ampSum_[i] = 0; cycles_[i] = 0;
      }
      st_.deadband = fmaxf(fmaxf(db_[0], db_[1]), fmaxf(db_[2], db_[3]));
      st_.gain = fminf((v200_[0] - v120_[0]), (v200_[1] - v120_[1])) / 80.0f;
      say("Deadband PWM fwd %.0f / %.0f, back %.0f / %.0f; gain %.2f mm/s per PWM; %.0f / %.0f mm/s at PWM 200",
          db_[0], db_[1], db_[2], db_[3], st_.gain, v200_[0], v200_[1]);
      next(s);
    }
    return pwm(0, 0);
  case 10: {                // relay test, 5 s; cycles counted after the first 2 s
    float out[2];
    for(int i = 0; i < 2; i++) {
      bool up = v[i] > RELAY_SPEED;
      out[i] = u0_[i] + (up ? -RELAY_PWM : RELAY_PWM);
      if(since(s) < 2.0f) { above_[i] = up; continue; }
      cMax_[i] = fmaxf(cMax_[i], v[i]); cMin_[i] = fminf(cMin_[i], v[i]);
      if(up && !above_[i]) {           // upward crossing: one cycle ends
        if(lastUp_[i] >= 0) { perSum_[i] += s.t - lastUp_[i]; ampSum_[i] += (cMax_[i] - cMin_[i]) / 2; cycles_[i]++; }
        lastUp_[i] = s.t; cMax_[i] = -1e9f; cMin_[i] = 1e9f;
      }
      above_[i] = up;
    }
    if(since(s) > 5.0f) next(s);
    return pwm(out[0], out[1]);
  }
  case 11:
    if(since(s) > 1.0f) {
      if(cycles_[0] < 3 || cycles_[1] < 3) return abort("relay test: no steady oscillation", s);
      float ku = 1e9f, tu = 0;
      for(int i = 0; i < 2; i++) {
        float a = ampSum_[i] / cycles_[i], period = perSum_[i] / cycles_[i];
        float k = 4 * RELAY_PWM / (3.14159265f * a) / encGain_;   // limit gain in the PID's units
        say("Relay wheel %c: %d cycles, period %.3f s, amplitude %.0f mm/s -> limit kp %.3f", i ? 'R' : 'L', cycles_[i], period, a, k);
        if(k < ku) { ku = k; tu = period; }
      }
      st_.ku = ku; st_.tu = tu;
      st_.kp = ku / 3.2f;                 // Tyreus-Luyben PI: cautious, little overshoot
      st_.ki = st_.kp / (2.2f * tu);
      Params np = p_; np.wheelKp = st_.kp; np.wheelKi = st_.ki;
      setParams(np);
      say("Station result: wheel kp %.3f, ki %.2f (start for the ground; motor deadband about PWM %.0f)", st_.kp, st_.ki, st_.deadband);
      finish("STATION");
    }
    return pwm(0, 0);
  }
  return pwm(0, 0);
}

// ======== ground helpers

DOAutotune::Command DOAutotune::standStill(const Sensors& s, float seconds) {
  if(since(s) < DT / 2) { restSum_ = 0; restN_ = 0; }
  if(since(s) > seconds - 1.0f) { restSum_ += s.pitch; restN_++; }
  if(since(s) > seconds) {
    rest_ = restSum_ / restN_; startPos_ = (s.posL + s.posR) / 2;
    say("Rest pitch %.1f deg", rest_);
    next(s);
  }
  return drive(0);
}

void DOAutotune::beginTrial(const Sensors& s, float v, float legT, float restT) {
  tr_ = Trial{};
  tr_.t0 = s.t; tr_.v = v; tr_.legT = legT; tr_.restT = restT; tr_.active = true;
  tr_.accTime = -1; tr_.t20 = tr_.t80 = -1;
  hp_.init(1.5f, DT);
}

DOAutotune::Command DOAutotune::runTrial(const Sensors& s, bool& done, bool& aborted) {
  done = aborted = false;
  float t = s.t - tr_.t0;
  float L = tr_.legT, R = tr_.restT;
  float v = 0;
  if(t >= 0.5f && t < 0.5f + L) v = tr_.v;
  else if(t >= 0.5f + L + R && t < 0.5f + 2 * L + R) v = -tr_.v;

  // safety first
  float dev = s.pitch - rest_;
  float dist = (s.posL + s.posR) / 2 - startPos_;
  // rocking: only in steady phases (cruising, standing), 0.8 s after the ramp last moved -- the swing at each
  // start and stop is wanted motion, not rocking
  float hf = hp_.f(s.pitch);
  // steady: the ramp has had time to finish after the last command change (from the command, not the ramp state:
  // in auto position the position controller keeps the ramp busy with small corrections)
  if(v != tr_.lastV) { tr_.lastV = v; tr_.vChange = t; }
  float rampTime = tr_.v / fmaxf(p_.accel, 1.0f) + (p_.jerk > 0 ? p_.accel / p_.jerk : 0);
  if(t > 0.5f && t - tr_.vChange > rampTime + 0.5f) { tr_.hfSum += hf * hf; tr_.hfN++; }
  float hfRms = tr_.hfN > 25 ? sqrtf(tr_.hfSum / tr_.hfN) : 0;
  if(fabsf(dev) > limits.abortPitch || fabsf(dist) > limits.abortDistance || hfRms > limits.abortRocking) {
    say("Limit: pitch %.1f deg from rest, %.0f mm from the start, rocking %.2f deg rms", dev, dist, hfRms);
    aborted = true;
    return drive(0);
  }

  // measures
  tr_.jolt = fmaxf(tr_.jolt, fabsf(s.pitchRate));
  tr_.lean = fmaxf(tr_.lean, fabsf(dev));
  if(t > 0.5f && s.pwmL * tr_.lastPwm < 0) tr_.flips++;
  if(s.pwmL != 0) tr_.lastPwm = s.pwmL;
  if(t > 0.5f) { float d = s.pwmL - tr_.prevPwm; tr_.dPwmSum += d * d; tr_.dPwmN++; }
  tr_.prevPwm = s.pwmL;
  if(tr_.accTime < 0 && t > 0.5f && t < 0.5f + L && vGround(s) >= 0.9f * tr_.v) tr_.accTime = t - 0.5f;
  if(t > 0.5f && t < 0.5f + L) {
    if(tr_.t20 < 0 && vGround(s) >= 0.2f * tr_.v) tr_.t20 = t;
    if(tr_.t80 < 0 && vGround(s) >= 0.8f * tr_.v) tr_.t80 = t;
  }
  bool moving = fabsf(s.rampAcc) > 1.0f;
  if(tr_.rampWasMoving && !moving) { tr_.inWindow = true; tr_.windowStart = t; tr_.wMin = 1e9f; tr_.wMax = -1e9f; }
  tr_.rampWasMoving = moving;
  if(tr_.inWindow) {
    float w = t - tr_.windowStart;
    if(moving || w > 1.3f) {
      if(tr_.wMax > tr_.wMin) tr_.swing = fmaxf(tr_.swing, tr_.wMax - tr_.wMin);
      tr_.inWindow = false;
    } else if(w > 0.3f) { tr_.wMin = fminf(tr_.wMin, s.pitch); tr_.wMax = fmaxf(tr_.wMax, s.pitch); }
  }
  if(t >= tr_.duration()) { done = true; tr_.active = false; }
  return drive(v);
}

bool DOAutotune::trialOK() const {
  float rms = tr_.hfN ? sqrtf(tr_.hfSum / tr_.hfN) : 0;
  float flipsPerS = tr_.flips / (tr_.duration() - 0.5f);
  float noise = tr_.dPwmN ? sqrtf(tr_.dPwmSum / tr_.dPwmN) : 0;
  return rms <= limits.rocking && flipsPerS <= limits.flips && noise <= limits.pwmNoise && tr_.swing <= limits.swing && tr_.lean <= limits.lean;
}

// ======== GROUND_WHEELS

DOAutotune::Command DOAutotune::stepGroundWheels(const Sensors& s) {
  switch(stage_) {
  case 0: return standStill(s, 1.5f);
  case 1:   // kp first (with a low ki), from the station's value
    kpSearch_ = true; round_ = 0;
    kpTrial_ = p_.wheelKp; kiTrial_ = fminf(p_.wheelKi, 0.3f);
    { Params np = p_; np.wheelKp = kpTrial_; np.wheelKi = kiTrial_; setParams(np); good_ = np; }
    beginTrial(s, WHEEL_V, 1.5f, 1.5f);
    next(s);
    // fall through
  case 2: {
    bool done, aborted;
    Command c = runTrial(s, done, aborted);
    if(aborted) return abort("pitch, distance or rocking beyond the limit", s);
    if(!done) return c;
    float rms = tr_.hfN ? sqrtf(tr_.hfSum / tr_.hfN) : 0, fl = tr_.flips / (tr_.duration() - 0.5f);
    float noise = sqrtf(tr_.dPwmSum / tr_.dPwmN);
    bool calm = rms <= limits.rocking && fl <= limits.flips && noise <= limits.pwmNoise;   // rocking and chatter only
    say("Wheel kp %.3f ki %.2f: rocking %.2f deg rms, PWM noise %.0f, %.1f sign changes/s, swing %.1f deg -> %s",
        p_.wheelKp, p_.wheelKi, rms, noise, fl, tr_.swing, calm ? "calm" : "LIMIT");
    if(calm) good_ = p_;
    round_++;
    Params np = p_;
    if(kpSearch_) {
      if(calm && kpTrial_ * KP_STEP <= KP_MAX) { kpTrial_ *= KP_STEP; np.wheelKp = kpTrial_; }
      else {
        np.wheelKp = calm ? kpTrial_ : KP_MARGIN * kpTrial_;
        if(!calm && round_ == 1) say("Already the first trial is restless: check the motor deadband and the station's kp");
        say("Wheel kp: %.3f", np.wheelKp);
        kpSearch_ = false; np.wheelKi = kiTrial_; good_ = np;
      }
    } else {
      if(calm && kiTrial_ * KI_STEP <= KI_MAX) { kiTrial_ *= KI_STEP; np.wheelKi = kiTrial_; }
      else {
        np = good_;
        if(!calm) np.wheelKi = KI_MARGIN * kiTrial_;
        setParams(np); good_ = np;
        say("Wheel result: kp %.3f, ki %.2f", np.wheelKp, np.wheelKi);
        finish("GROUND_WHEELS");
        return drive(0);
      }
    }
    setParams(np);
    stage_ = 3; stageT0_ = s.t;          // stand a moment, then the next trial
    return drive(0);
  }
  case 3:   // pause between trials: let the swing settle, then start the next one where the droid stands
    if(since(s) > 1.5f) { startPos_ = (s.posL + s.posR) / 2; beginTrial(s, WHEEL_V, 1.5f, 1.5f); stage_ = 2; stageT0_ = s.t; }
    return drive(0);
  }
  return drive(0);
}

// ======== BALANCE

DOAutotune::Command DOAutotune::stepBalance(const Sensors& s) {
  switch(stage_) {
  case 0: return standStill(s, 1.5f);
  case 1: {  // feed-forward fit: constant acceleration 500 mm/s^2 (no jerk limit, no feed-forward), 0.4 m/s
    Params np = p_; np.accel = 500; np.jerk = 0; np.ffAccel = np.ffSpeed = 0; setParams(np);
    sVV_ = sVY_ = sAA_ = sAY_ = sAV_ = 0; aFilt_ = 0; vPrevOK_ = false; phaseKind_ = 0; phaseStart_ = 0;
    beginTrial(s, BAL_V, 1.4f, 2.0f);
    next(s);
  } // fall through
  case 2: {
    bool done, aborted;
    Command c = runTrial(s, done, aborted);
    if(aborted) return abort("pitch, distance or rocking beyond the limit", s);
    // Only steady phases count, from 0.3 s into each: the lean needs that long to follow (the body swings
    // around it), and the build-up would pull the fit towards 0. a and v: the droid's own, over ground.
    float vg = vGround(s) / 1000;
    if(vPrevOK_) aFilt_ += ((vg - vPrev_) / DT - aFilt_) * 0.3f;   // ~3 Hz low-pass
    vPrev_ = vg; vPrevOK_ = true;
    int kind = fabsf(s.rampAcc) > 1.0f ? 2 : (fabsf(s.rampVel) > 0.9f * BAL_V ? 1 : 0);   // 2 accelerating, 1 cruising
    float t = s.t - tr_.t0;
    if(kind != phaseKind_) { phaseKind_ = kind; phaseStart_ = t; }
    if(t - phaseStart_ > 0.3f) {
      float y = s.pitch - rest_;
      if(kind == 1) { sVV_ += vg * vg; sVY_ += vg * y; }
      if(kind == 2) { sAA_ += aFilt_ * aFilt_; sAY_ += aFilt_ * y; sAV_ += aFilt_ * vg; }
    }
    if(!done) return c;
    if(sVV_ < 1e-3f || sAA_ < 1e-3f) return abort("feed-forward fit: not enough steady driving", s);
    float kv = sVY_ / sVV_;
    float ka = (sAY_ - kv * sAV_) / sAA_;
    say("Lean fit: %.1f deg per m/s^2, %.1f deg per m/s", ka, kv);
    Params np = good_; np.ffAccel = ka; np.ffSpeed = kv; setParams(np);
    level_ = 0; cand_ = 0; best_ = np; lastAcc_ = 0; levelFound_ = false;
    stage_ = 3; stageT0_ = s.t;
    return drive(0);
  }
  case 3: {  // pause, then the next candidate at this level
    if(since(s) < 1.5f) return drive(0);
    Params np = best_;
    np.accel = LEVELS[level_]; np.jerk = JERK_PER_ACCEL * np.accel;
    switch(cand_) {
    case 1: np.balKp = best_.balKp * 1.3f; break;
    case 2: np.balKp = best_.balKp / 1.3f; break;
    case 3: np.balKd = best_.balKd + 1.0f; break;
    case 4: np.balKd = best_.balKd >= 1.0f ? best_.balKd - 1.0f : best_.balKd + 2.0f; break;
    }
    setParams(np);
    startPos_ = (s.posL + s.posR) / 2;
    beginTrial(s, BAL_V, 1.2f, 2.0f);
    stage_ = 4; stageT0_ = s.t;
  } // fall through
  case 4: {
    bool done, aborted;
    Command c = runTrial(s, done, aborted);
    if(aborted) return abort("pitch, distance or rocking beyond the limit", s);
    if(!done) return c;
    bool ok = trialOK();
    float acc = tr_.t20 > 0 && tr_.t80 > tr_.t20 ? 0.6f * BAL_V / (tr_.t80 - tr_.t20) : 0;   // mm/s^2 achieved, 20..80 %
    say("accel %4.0f kp %4.1f kd %.1f: reached %.2f m/s^2, swing %.1f, lean %.1f, rocking %.2f, jolt %.0f deg/s, flips %d -> %s",
        p_.accel, p_.balKp, p_.balKd, acc / 1000, tr_.swing, tr_.lean, tr_.hfN ? sqrtf(tr_.hfSum / tr_.hfN) : 0.0f, tr_.jolt, tr_.flips, ok ? "ok" : "no");
    if(ok && (!levelFound_ || tr_.swing < bestSwing_)) { levelFound_ = true; bestSwing_ = tr_.swing; levelBest_ = p_; levelAcc_ = acc; }
    cand_++;
    if(cand_ <= 4) { stage_ = 3; stageT0_ = s.t; return drive(0); }
    // level finished: go on as long as some candidate stays within the limits and the droid still follows the
    // ramp (below 60 % of it the physical limit is reached: more ramp only means more lean)
    bool follows = levelFound_ && levelAcc_ >= 0.6f * LEVELS[level_];
    if(levelFound_ && follows) { best_ = levelBest_; good_ = levelBest_; }   // else keep the level before
    if(!follows || level_ + 1 >= NUM_LEVELS) {
      setParams(good_);
      if(!levelFound_) say("Accel %.0f: no candidate within the limits", LEVELS[level_]);
      else if(!follows) say("Accel %.0f: the droid reaches only %.0f, the physical limit", LEVELS[level_], levelAcc_);
      say("Balance result: accel %.0f, jerk %.0f, kp %.1f, kd %.1f, feed-forward %.1f deg per m/s^2, %.1f deg per m/s",
          good_.accel, good_.jerk, good_.balKp, good_.balKd, good_.ffAccel, good_.ffSpeed);
      finish("BALANCE");
      return drive(0);
    }
    lastAcc_ = levelAcc_;
    level_++; cand_ = 0; levelFound_ = false;
    stage_ = 3; stageT0_ = s.t;
    return drive(0);
  }
  }
  return drive(0);
}
