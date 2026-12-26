#if !defined(DOAUTOTUNE_H)
#define DOAUTOTUNE_H

// Autotune for D-O's drive. Plain C++, no Arduino: the same code runs against the simulator on a computer.
// The droid calls step() at the drive rate (50 Hz) and carries out the returned command; no recorded logs, only
// running statistics, so it fits the SAMD21.
//
// Three phases, each started on its own:
//  STATION  wheels free, body held in the station. Checks that it really is in the station (a short pulse must not
//           move the body), measures the motor deadband and gain, then a relay test per wheel: the wheel speed
//           swings steadily around a set speed, amplitude and period give the limit gain. Result: wheel kp and a
//           starting ki (Tyreus-Luyben, cautious). The station has no load on the bearings and only the wheels'
//           inertia: a safe starting point, not the result.
//  GROUND_WHEELS  on the ground, balancing. A short forward-stop-back manoeuvre per trial. First wheel kp goes
//           up in steps until the motors chatter, then ki until the body rocks (pitch above 1.5 Hz). Each result
//           is a margin below its limit. (The station's limit kp is far too low for the ground: there a wheel
//           moves only itself, on the ground ten times the inertia.)
//  BALANCE  on the ground. Fits the lean feed-forward (pitch against the droid's acceleration and speed), then
//           raises the ramp acceleration level by level; at each level tries balance kp / kd around the best so far.
//           Goal: the highest acceleration without visible swing, rocking or chatter, and within a lean limit.
//
// Ground phases abort (and go back to the last good values) if the pitch leaves the limit, the droid moves too far
// from its start or the rocking gets strong. The new values are only proposals: the caller decides whether to keep
// and save them.
class DOAutotune {
public:
  enum Phase { IDLE, STATION, GROUND_WHEELS, BALANCE, DONE, ABORTED };

  //! Sensor values at each step. Speeds mm/s (filtered encoder speed, relative to the body), positions mm,
  //! pitch deg and pitch rate deg/s (IMU convention: driving forward leans to negative pitch), PWM -255..255.
  //! rampVel / rampAcc: the drive's speed ramp (mm/s, mm/s^2).
  struct Sensors { float t, velL, velR, posL, posR, pitch, pitchRate, pwmL, pwmR, rampVel, rampAcc; };
  //! The parameters it tunes. Units as in the firmware / simulator.
  struct Params { float wheelKp, wheelKi, balKp, balKd, ffAccel, ffSpeed, accel, jerk; };
  //! PWM: set the motors directly (station phase). DRIVE: normal control with this speed goal (mm/s).
  struct Command { enum Kind { PWM, DRIVE } kind; float pwmL, pwmR, vel; };
  //! What counts as acceptable, and when to abort
  struct Limits {
    float swing = 3.0f;        // deg, peak-to-peak pitch swing left 0.3..1.3 s after a ramp ends
    float rocking = 0.5f;      // deg rms of the pitch above 1.5 Hz during a manoeuvre
    float flips = 3.0f;        // PWM sign changes per second (audible chatter)
    float pwmNoise = 30.0f;    // rms PWM change from one step to the next (audible chatter, also while driving)
    float lean = 20.0f;        // deg, largest lean from rest while accelerating or braking
    float abortPitch = 30.0f;  // deg from rest: abort at once
    float abortRocking = 3.0f; // deg rms: abort at once
    float abortDistance = 600; // mm from the start: abort at once
  };
  struct StationResult { float deadband, gain, ku, tu, kp, ki; };

  //! encGain: the wheel speed PID's control gain (PWM = (kp e + ki int e) * encGain, encoder ticks per mm).
  //! wheelRadius: mm. log: prints a line (may be null).
  DOAutotune(float encGain, float wheelRadius, void (*log)(const char*) = nullptr):
    encGain_(encGain), radius_(wheelRadius), log_(log) {}

  Limits limits;

  void start(Phase phase, const Params& current);
  void stop() { phase_ = IDLE; }
  Command step(const Sensors& s);

  Phase phase() const { return phase_; }
  //! The parameters to use now (trials change them); paramsChanged() is true once after each change
  const Params& params() const { return p_; }
  bool paramsChanged() { bool c = changed_; changed_ = false; return c; }
  const StationResult& station() const { return st_; }

protected:
  // one ground manoeuvre: stand, +V, stand, -V, stand
  struct Trial {
    float t0, v, legT, restT;
    bool active;
    float jolt, swing, lean, hfSum, accTime; int hfN, flips; float lastPwm;
    float prevPwm, dPwmSum; int dPwmN;
    float lastMoving;   // when the ramp last moved (trial time)
    float t20, t80;     // when the droid passed 20 % / 80 % of the speed (first leg)
    float lastV, vChange; // the speed command and when it last changed (trial time)
    bool rampWasMoving; float windowStart, wMin, wMax; bool inWindow;
    float duration() const { return 0.5f + 2 * (legT + restT); }
  };
  struct HighPass { float a, x1 = 0, y1 = 0, x2 = 0, y2 = 0;
    void init(float fc, float dt) { float rc = 1.0f / (6.2831853f * fc); a = rc / (rc + dt); x1 = y1 = x2 = y2 = 0; }
    float f(float x) { y1 = a * (y1 + x - x1); x1 = x; y2 = a * (y2 + y1 - x2); x2 = y1; return y2; } };

  Command pwm(float l, float r) { Command c; c.kind = Command::PWM; c.pwmL = l; c.pwmR = r; c.vel = 0; return c; }
  Command drive(float v) { Command c; c.kind = Command::DRIVE; c.pwmL = c.pwmR = 0; c.vel = v; return c; }
  void next(const Sensors& s) { stage_++; stageT0_ = s.t; }
  float since(const Sensors& s) const { return s.t - stageT0_; }
  void say(const char* fmt, ...);
  Command abort(const char* why, const Sensors& s);
  void finish(const char* what);
  void setParams(const Params& p) { p_ = p; changed_ = true; }

  Command stepStation(const Sensors& s);
  Command stepGroundWheels(const Sensors& s);
  Command stepBalance(const Sensors& s);

  // ground helpers
  Command standStill(const Sensors& s, float seconds);   // measures rest pitch and start position
  void beginTrial(const Sensors& s, float v, float legT, float restT);
  Command runTrial(const Sensors& s, bool& done, bool& aborted);
  bool trialOK() const;
  float vGround(const Sensors& s) const { return (s.velL + s.velR) / 2 + radius_ * s.pitchRate * 0.01745329f; }

  float encGain_, radius_;
  void (*log_)(const char*);
  Phase phase_ = IDLE;
  int stage_ = 0;
  float stageT0_ = 0;
  Params p_{}, good_{};
  bool changed_ = false;
  bool phaseUsesDrive_ = false;   // ground phases: stop with a speed goal of 0; station: PWM 0
  StationResult st_{};

  // station
  float pitch0_ = 0, maxDev_ = 0, vSumL_ = 0, vSumR_ = 0; int vN_ = 0;
  float dbPwm_[2] = {0, 0}, db_[4] = {0, 0, 0, 0}; bool dbDone_[2] = {false, false};
  float v120_[2] = {0, 0}, v200_[2] = {0, 0}, u0_[2] = {0, 0};
  bool above_[2] = {false, false}; float lastUp_[2] = {0, 0}, cMax_[2] = {0, 0}, cMin_[2] = {0, 0};
  float perSum_[2] = {0, 0}, ampSum_[2] = {0, 0}; int cycles_[2] = {0, 0};

  // ground
  float rest_ = 0, startPos_ = 0, restSum_ = 0; int restN_ = 0;
  Trial tr_{};
  HighPass hp_;
  float kiTrial_ = 0, kpTrial_ = 0;
  bool kpSearch_ = true;
  int round_ = 0;
  // balance
  // lean fit from steady phases: kv from cruising (lean against speed), ka from constant acceleration / braking
  float sVV_ = 0, sVY_ = 0, sAA_ = 0, sAY_ = 0, sAV_ = 0;
  float aFilt_ = 0, vPrev_ = 0, phaseStart_ = 0; bool vPrevOK_ = false; int phaseKind_ = 0;
  int level_ = 0, cand_ = 0;
  Params best_{}, levelBest_{};
  float bestSwing_ = 0, lastAcc_ = 0, levelAcc_ = 0;
  bool levelFound_ = false;
};

#endif // DOAUTOTUNE_H
