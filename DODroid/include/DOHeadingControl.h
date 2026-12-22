#if !defined(DOHEADINGCONTROL_H)
#define DOHEADINGCONTROL_H

// Heading estimate and heading control for the drive. Plain arithmetic, no Arduino: it also compiles on a computer.
// Angles in degrees, + = counter-clockwise (left) seen from above, like the IMU's heading.
//
// Estimate: the gyro, with its drift learned from the wheels. While driving, the wheels are the worse sensor (track
// only 95 mm: 1 % difference between the tyres at 0.2 m/s is 1.2 deg/s, and turns come out ~5 % too large), so they
// only count while D-O stands still. Then they know the rate exactly, and what the gyro measures beyond it is drift.
//
// Control: the turn command is a rate. It moves a heading target, and the deviation from that corrects the wheel
// speeds. Driving without a turn command the target stays, so D-O drives straight. Standing, it isn't held: against
// the static friction the correction would only swing D-O slowly back and forth.
class DOHeadingControl {
public:
  //! kp: turn rate per heading error (1/s); kd: share of the turn rate error added on top. The wheel speed loops are
  //! slow (friction, mostly integral), without kd the correction comes too late and D-O swings. kp = kd = 0: off.
  void setParameters(float kp, float kd, float trackMM) { kp_ = kp; kd_ = kd; trackMM_ = trackMM; }

  //! Every cycle: calibrated gyro heading rate (deg/s), pitch and roll (deg), wheel positions (mm), time step (s)
  void update(float gyroRate, float pitch, float roll, float leftMM, float rightMM, float dt);
  //! Take the present heading as the target (drive switched on)
  void reset() { target_ = heading_; err_ = 0; }
  //! vel: commanded speed (mm/s). rot: wheel speed for turning (mm/s, + = right, added left and subtracted right).
  //! Returns the corrected rot.
  float control(float vel, float rot, float dt);

  float heading() { return heading_; }
  float error()   { return err_; }      // target - heading, deg
  float bias()    { return bias_; }     // learned gyro drift, deg/s
  float rateCommand(float rot) { return -rot * 2.0f / trackMM_ * R2D; }

protected:
  static constexpr float R2D = 57.29578f;
  static constexpr float WINDOW = 1.0f;           // s, standing still is judged over this
  static constexpr float STILL_MM = 1.0f;         // a wheel that moved less than this in a window stands still
  static constexpr float MAX_RESIDUAL = 3.0f;     // deg/s, more isn't drift: somebody turns the droid
  static constexpr float MAX_BIAS = 5.0f;         // deg/s
  static constexpr float BIAS_GAIN = 0.2f;        // share of the residual learned per window
  static constexpr float MIN_VEL = 20.0f;         // mm/s, below this and without a turn command: standing
  static constexpr float ERR_DEADBAND = 0.3f;     // deg
  static constexpr float MAX_ERR_TURNING = 10.0f; // deg the target may lead: what D-O still turns after release
  static constexpr float MAX_ERR_HOLDING = 20.0f; // deg, pushed further than this it gives way
  static constexpr float MAX_CORRECTION = 200.0f; // mm/s

  float kp_ = 0, kd_ = 0, trackMM_ = 95;
  float heading_ = 0, target_ = 0, err_ = 0, bias_ = 0;
  float lastRate_ = 0;
  float winTime_ = 0, winTurn_ = 0, winLeft_ = 0, winRight_ = 0;
  bool first_ = true;
};

#endif // DOHEADINGCONTROL_H
