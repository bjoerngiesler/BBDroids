#if !defined(BB8AUTOTUNE_H)
#define BB8AUTOTUNE_H

#include <math.h>

// BALANCE_FF (lean feedforward, S-curve) needs both in the controller, which BB-8's firmware doesn't have yet: built
// only off the droid (simulator) unless BB8AUTOTUNE_FF=1. Costs about 8 KB.
#if !defined(BB8AUTOTUNE_FF)
#if defined(ARDUINO)
#define BB8AUTOTUNE_FF 0
#else
#define BB8AUTOTUNE_FF 1
#endif
#endif

// Autotune for BB-8's drive and roll. Plain C++, no Arduino: the same code runs against the simulator on a computer
// (BBDroids Simulator, BB-8 plugin). The droid calls step() at 50 Hz in velocity mode and carries out the returned
// command (a speed goal and a roll goal); no recorded logs, only running statistics, so it fits the SAMD21.
//
// Three phases, each started on its own, all on the ground with the droid balancing:
//  DRIVE_LOOP  forward-stop-back trials at a moderate speed. The drive speed kp goes up in steps until the motor
//           chatters (PWM noise, sign changes), then ki until the pendulum rocks (pitch above 1.5 Hz while the speed
//           should be steady) or swings more after the ramps. Each result is a margin below its limit.
//  BALANCE  a coordinate search over balance kp / kd at the present speed ramp for the least swing after the ramps,
//           as long as BB-8 reaches limits.follow of the goal speed (the balance kp trades one for the other, so this
//           share is the caller's choice) and stays within the lean, rocking and chatter limits. The ramp itself stays:
//           without feedforward BB-8 saturates at about 0.6 m/s^2 over the ground whatever the ramp (the balance loop
//           fights the lean; simulator), a faster ramp mostly adds swing. BALANCE_FF tunes the ramp too.
//
// The balance and roll searches score each trial by its goal (swing, settling time) plus a penalty for every limit it
// breaks, so they also work their way back from values outside the limits; only a result within them is kept.
//  BALANCE_FF  with lean feedforward (balance goal += ffAccel * ramp acceleration + ffSpeed * ramp speed) and an
//           S-curve (jerk) on the ramp. First fits the lean from trials at a constant ramp (lean = ka * a + kv * v, a
//           and v over the ground), then raises the ramp level by level and tries balance kp / kd and the jerk at each,
//           for the least swing within the speed share, lean, chatter and dome load limits, as long as the droid
//           follows the ramp. With the feedforward the balance loop no longer holds BB-8 back, so the ramp means
//           something again; the dome's magnets are what limits it (estimated from the encoder, gyro, IMU pitch and
//           dome pitch: (a * cos h + L * h'')/g - sin h, h the dome's tilt; the simulator's true value is up to ~10 %
//           higher).
//  ROLL     standing still: roll steps of +-ROLL_STEP deg. A coordinate search over roll kp / ki / kd for the
//           shortest settling time, within the overshoot, servo load and residual oscillation limits. Each round also
//           tries all three gains x 0.6, the way out of an oscillation.
//
// Every phase aborts (and goes back to the last good values) if pitch or roll leave their limits or the droid moves
// too far from its start. The new values are only proposals: the caller decides whether to keep and store them.
class BB8Autotune {
public:
  enum Phase { IDLE, DRIVE_LOOP, BALANCE, ROLL, BALANCE_FF, DONE, ABORTED };

  //! Sensor values at each step. speed: drive encoder speed (mm/s, filtered), pos: drive encoder position (mm),
  //! pitch / roll: IMU (deg), pwm: drive motor -255..255, rampVel: the ramped speed setpoint (mm/s),
  //! rollLoad: roll servo load, 0..1 of its stall torque. Only BALANCE_FF needs the last three: rampAcc: the ramp's
  //! acceleration (mm/s^2), pitchRate: gyro (deg/s, sign of d(pitch)/dt), domePitch: the dome's tilt relative to the
  //! body around the sphere centre (deg, the dome's tilt from vertical is pitch + domePitch)
  struct Sensors { float t, speed, pos, pitch, roll, pwm, rampVel, rollLoad, rampAcc, pitchRate, domePitch; };
  //! The parameters it tunes. Units as in BB8Config.h. decel 0: same as accel. ffAccel: deg per m/s^2, ffSpeed: deg
  //! per m/s, jerk: mm/s^3 (0 = no S-curve); only BALANCE_FF changes these three.
  struct Params { float driveKp, driveKi, balKp, balKd, accel, decel, rollKp, rollKi, rollKd, ffAccel, ffSpeed, jerk; };
  //! What to drive: speed goal (mm/s, velocity mode) and roll goal (deg, + = the IMU's roll grows)
  struct Command { float vel, rollGoal; };
  struct Limits {
    float pwmNoise = 25.0f;     // rms PWM change from one step to the next while the speed should be steady (chatter)
    float flips = 3.0f;         // PWM reversals per second while the speed should be steady (chatter)
    float flipMin = 5.0f;       // a reversal counts only if the PWM is at least this far from 0 on both sides
    float rocking = 0.6f;       // deg rms of the pitch above 1.5 Hz while the speed should be steady
    float swing = 4.0f;         // drive loop, ki search: deg peak-to-peak pitch 0.3..1.3 s after a ramp ends; the limit is
                                // the larger of this and swingGrowth times the swing of the first trial with the new kp
    float swingGrowth = 1.15f;
    float lean = 18.0f;         // deg pitch from rest while accelerating or braking
    float follow = 0.8f;        // balance phase: the speed (mean over the last 0.5 s of a 2 s leg) must reach this share of the
                                // goal. The balance kp trades swing for speed: a higher kp swings less but holds BB-8 back
                                // more (sim: kp 12 / 25 / 52 -> 94 / 82 / 66 % of the goal speed, swing 18 / 10 / 3 deg)
    float rollOvershoot = 0.15f;// share of the roll step
    float rollLoad = 0.6f;      // of the roll servo's stall torque
    float rollResidual = 0.3f;  // deg rms of the roll error in the last 0.8 s of each hold
    float leanFF = 28.0f;       // BALANCE_FF: deg pitch from rest (with the feedforward BB-8 leans more to accelerate)
    float domeLoad = 0.6f;      // BALANCE_FF: dome magnet load estimate, in g (tangential force / dome shell weight).
                                // Simulator: the magnets hold 1.2 g, so 0.6 is half of it (the estimate reads low)
    float rampFollow = 0.6f;    // BALANCE_FF: the acceleration reached must be this share of the ramp's
    float abortPitch = 38.0f;   // deg from rest: abort at once
    float abortRoll = 25.0f;    // deg: abort at once
    float abortDistance = 1500; // mm from the start: abort at once (roll phase: a third of it)
  };
  static constexpr float DRIVE_V = 500;      // mm/s, drive loop trials
  static constexpr float BALANCE_V = 600;    // mm/s, balance trials
  static constexpr float ROLL_STEP = 8;      // deg

  //! radius: the sphere's (mm), domeL: the dome shell's centre of mass above the sphere centre (mm)
  explicit BB8Autotune(void (*log)(const char*) = nullptr, float radius = 254, float domeL = 307):
    log_(log), radius_(radius), domeL_(domeL) {}

  Limits limits;

  void start(Phase phase, const Params& current);
  void stop() { phase_ = IDLE; }
  Command step(const Sensors& s);

  Phase phase() const { return phase_; }
  //! The parameters to use now (trials change them); paramsChanged() is true once after each change
  const Params& params() const { return p_; }
  bool paramsChanged() { bool c = changed_; changed_ = false; return c; }

protected:
  // A trial: up to 6 segments of (duration, speed goal, roll goal), measured as it runs
  struct Segment { float dur, vel, roll; };
  struct Trial {
    Segment seg[6]; int n = 0, cur = 0;
    float t0 = 0, segT0 = 0;
    bool active = false;
    // drive metrics
    float pwmPrev = 0, dPwmSum = 0, hfSum = 0, steadyT = 0; int dPwmN = 0, hfN = 0, flips = 0;
    float lean = 0, swing = 0, rampStill = 0, wMin = 0, wMax = 0, follow = 1; bool inWindow = false, rampMoving = false;
    float lastRamp = 0, lastMove = -10;
    float folSum = 0; int folN = 0;   // speed over the last 0.5 s of the first leg
    float c20 = -1, c60 = -1;
    // dome load estimate (BALANCE_FF)
    float vgPrev = 0, aF = 0, hPrev = 0, hdF = 0, hdPrev = 0, hddF = 0, domeLoad = 0; int domeN = 0;   // when the speed crossed 20 / 60 % of the first leg's goal (s into the leg)
    float reached() const { return (c20 >= 0 && c60 > c20) ? 0.4f * fabsf(seg[1].vel) / (c60 - c20) : 0; }
    // roll metrics
    float over = 0, settle = 0, resSum = 0, load = 0; int resN = 0; bool unsettled = false;
    float stepFrom = 0, stepPeak = 0, stepLast = 0;
    float duration() const { float d = 0; for(int i = 0; i < n; i++) d += seg[i].dur; return d; }
  };
  struct HighPass { float a = 0, x1 = 0, y1 = 0, x2 = 0, y2 = 0;
    void init(float fc, float dt) { float rc = 1.0f / (6.2831853f * fc); a = rc / (rc + dt); x1 = y1 = x2 = y2 = 0; }
    float f(float x) { y1 = a * (y1 + x - x1); x1 = x; y2 = a * (y2 + y1 - x2); x2 = y1; return y2; } };

  void say(const char* fmt, ...);
  Command abort(const char* why, const Sensors& s);
  void finish(const char* what);
  void setParams(const Params& p) { p_ = p; changed_ = true; }
  Command hold() const { Command c; c.vel = 0; c.rollGoal = 0; return c; }

  Command stepDriveLoop(const Sensors& s);
  Command stepBalance(const Sensors& s);
  Command stepRoll(const Sensors& s);

  bool standStill(const Sensors& s, float seconds);   // true when done: rest pitch, start position
  void beginDriveTrial(const Sensors& s, float v, float legT, float restT);
  void beginRollTrial(const Sensors& s, float hold);
  Command runTrial(const Sensors& s, bool& done, bool& aborted);
  bool driveCalm() const;      // no chatter, no rocking
  void setBaseline();          // drive loop's swing limit relative to the first trial with the new kp
  float swingLimit_ = 0;
  static bool same(const Params& a, const Params& b) {
    return fabsf(a.rollKp - b.rollKp) < 1e-4f && fabsf(a.rollKi - b.rollKi) < 1e-4f && fabsf(a.rollKd - b.rollKd) < 1e-4f; }
  Command rollRoundDone();     // after the last candidate of a round
  Command stepBalanceFF(const Sensors& s);
  float vGround(const Sensors& s) const { return s.speed - radius_ * s.pitchRate * 0.017453293f; }   // mm/s
  bool rollOK() const;
  float rollScore() const;     // settling time + penalties
  float balScore() const;      // swing + penalties
  //! within the limits beats outside them; then the lower score
  static bool better(bool okA, float a, bool okB, float b) { return okA != okB ? okA : a < b; }
  static float over(float v, float lim) { return v > lim ? (v - lim) / lim : 0; }

  void (*log_)(const char*);
  float radius_, domeL_;
  // BALANCE_FF: lean fit sums (y = ka * a + kv * v) and the level search
  float sAA_ = 0, sAV_ = 0, sVV_ = 0, sAY_ = 0, sVY_ = 0, fitAF_ = 0, fitVPrev_ = 0; bool fitPrevOK_ = false;
  int phaseKind_ = 0; float phaseStart_ = 0;
  int ffLevel_ = 0, ffCand_ = 0; Params ffBest_{}, ffLevelBest_{}; float ffBestSwing_ = 0, ffLevelReached_ = 0; bool ffLevelFound_ = false;
  Phase phase_ = IDLE;
  int stage_ = 0;
  float stageT0_ = 0;
  Params p_{}, good_{};
  bool changed_ = false;

  float rest_ = 0, startPos_ = 0, restSum_ = 0, rollRest_ = 0; int restN_ = 0;
  float prevPitch_ = 0;
  Trial tr_;
  HighPass hp_;
  // searches
  float kpTrial_ = 0, kiTrial_ = 0; bool kpSearch_ = true, kiFirst_ = false; int round_ = 0;
  Params balBest_{}, balRoundBest_{}, balPrevBase_{}; float balBestScore_ = 0, balRoundScore_ = 0; bool balBestOK_ = false, balRoundOK_ = false;
  int balCand_ = 0; bool balHavePrev_ = false;
  static bool sameBal(const Params& a, const Params& b) {
    return fabsf(a.balKp - b.balKp) < 1e-3f && fabsf(a.balKd - b.balKd) < 1e-3f; }
  Command balRoundDone();
  Params rollBest_{}; float rollBestScore_ = 0; int rollCand_ = 0; Params rollRoundBest_{}; float rollRoundScore_ = 0; bool rollBestOK_ = false, rollRoundOK_ = false;
  Params rollPrevBase_{}; bool rollHavePrev_ = false;
};

#endif // BB8AUTOTUNE_H
