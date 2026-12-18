// Extended telemetry: the channels the Transmitter shows in its Telemetry tab and animates the D-O model from.
//
// Names, units and signs as in the D-O model's bindings (BBRemotes apps/models/DO/model.urdf) and the BBRemotes
// Simulator (apps/Simulator/src/SimTelemetry.cpp), so the same model and the same plots work for both, and a
// sim-to-real comparison compares like with like. Conventions: ROS REP-103 -- x forward, y left, z up, angles
// counter-clockwise about the axis (pitch + = nose down), radians, metres.
//
// IMU angles: pitch and roll as reported. The heading as reported is already counter-clockwise: wheels, IMU and
// marker bearings in a recorded run (2026-12-13) agree only that way. It used to be reversed here, like the model's
// base telemetry binding (BBRemotes apps/models/DO/model.urdf, state heading) still is -- check that one too. The getters run in protocol_.step() when a frame goes out; they
// only read values the control loop has already updated (the servos' present positions are cached by Servos).

#include "DODroid.h"
#include "DOConfig.h"

static const float D2R = M_PI / 180.0f;
static const float WHEEL_RADIUS_MM = WHEEL_CIRCUMFERENCE / (2 * M_PI);

static float wrapPi(float a) {
  a = fmodf(a + M_PI, 2 * M_PI);
  return a < 0 ? a + M_PI : a - M_PI;
}

// Servo position relative to its centre (180 degrees); 0 if the servo isn't there (presentPos() would say 0 = -180)
static float servoRel(uint8_t id, bool goal) {
  if(!Servos::servos.hasServoWithID(id)) return 0;
  return (goal ? Servos::servos.goalPos(id) : Servos::servos.presentPos(id)) - 180.0f;
}

// The optional HeadCam (Utilities/HeadCam) stamps its images with our clock: it gets our time since boot in
// microseconds over I2C ten times a second and works out the offset to its own. 64 bits, because micros() wraps
// after 71 minutes; divided by 1000 it is millis(), which the telemetry frames carry. While the HeadCam doesn't
// answer, we only look for it every 5 s. A write is 10 bytes, about 100 us at 1 MHz.
void DODroid::syncHeadCam() {
  static uint64_t us64 = 0;
  static uint32_t lastUs = 0;
  uint32_t us = micros();
  us64 += (uint32_t)(us - lastUs);      // called every cycle, so a wrap is always noticed
  lastUs = us;

  unsigned long now = millis();
  if(now - headCamLastMS_ < (headCamPresent_ ? 100UL : 5000UL)) return;
  headCamLastMS_ = now;
  uint8_t msg[9] = {'T'};
  for(int i = 0; i < 8; i++) msg[1 + i] = uint8_t(us64 >> (8 * i));
  Wire.beginTransmission(HEADCAM_ADDR);
  Wire.write(msg, sizeof(msg));
  bool present = Wire.endTransmission() == 0;
  if(present != headCamPresent_) LOG(LOG_INFO, "HeadCam %s\n", present ? "found, sending clock" : "gone");
  headCamPresent_ = present;
}

void DODroid::updateOdometry() {
  unsigned long now = millis();
  if(odomLastMS_ != 0 && imu_.available()) {
    float dt = (now - odomLastMS_) / 1000.0f;
    if(dt > 0 && dt < 0.5f) {
      float p, r, h;
      imu_.getFilteredPRH(p, r, h);
      float yaw = h * D2R;   // the IMU's heading is already counter-clockwise (checked against wheels and camera, 2026-12-13)
      float v = (leftEncoder_.presentSpeed() + rightEncoder_.presentSpeed()) / 2000.0f;   // m/s
      odomX_ += v * cosf(yaw) * dt;
      odomY_ += v * sinf(yaw) * dt;
    }
  }
  odomLastMS_ = now;
}

void DODroid::registerTelemetryChannels() {
  TelemetryRegistry& reg = TelemetryRegistry::global();
  auto imuPRH = [this](int which) -> float {
    if(!imu_.available()) return 0;
    float v[3];
    imu_.getFilteredPRH(v[0], v[1], v[2]);
    return v[which];
  };
  auto gyro = [this](int which) -> float {
    if(!imu_.available()) return 0;
    float v[3];
    imu_.getGyroMeasurement(v[0], v[1], v[2]);   // pitch, roll, heading rates (deg/s)
    return v[which];
  };

  // Base: where the droid is and where it heads (odometry over ground, from the start)
  reg.group("base")
    .add("x", TELEM_UNIT_M, 0.01f, [this] { return odomX_; })
    .add("y", TELEM_UNIT_M, 0.01f, [this] { return odomY_; })
    .add("yaw", TELEM_UNIT_RAD, 0.001f, [imuPRH] { return wrapPi(imuPRH(2) * D2R); })
    .add("speed", TELEM_UNIT_M_S, 0.001f, [this] { return (leftEncoder_.presentSpeed() + rightEncoder_.presentSpeed()) / 2000.0f; })
    .add("yaw_rate", TELEM_UNIT_RAD_S, 0.001f, [gyro] { return gyro(2) * D2R; })
    .add("roll", TELEM_UNIT_RAD, 0.001f, [imuPRH] { return imuPRH(1) * D2R; });

  // Body: chassis (= IMU) pitch, + = nose down; neck relative to the chassis, + = forward
  reg.group("body")
    .add("pitch", TELEM_UNIT_RAD, 0.001f, [imuPRH] { return imuPRH(0) * D2R; })
    .add("pitch_rate", TELEM_UNIT_RAD_S, 0.001f, [gyro] { return gyro(0) * D2R; })
    .add("neck_rel", TELEM_UNIT_RAD, 0.001f, [] { return -servoRel(SERVO_NECK, false) / NECK_GEAR * D2R; })
    .add("neck_servo", TELEM_UNIT_DEG, 0.01f, [] { return servoRel(SERVO_NECK, true); });   // goal, + = neck backward

  // Drive: wheels relative to the chassis (encoders), motor commands, speed setpoints
  reg.group("drive")
    .add("wheelL_ang", TELEM_UNIT_RAD, 0.001f, [this] { return wrapPi(leftEncoder_.presentPosition(true) / WHEEL_RADIUS_MM); })
    .add("wheelR_ang", TELEM_UNIT_RAD, 0.001f, [this] { return wrapPi(rightEncoder_.presentPosition(true) / WHEEL_RADIUS_MM); })
    .add("wheelL_vel", TELEM_UNIT_RAD_S, 0.001f, [this] { return leftEncoder_.presentSpeed() / WHEEL_RADIUS_MM; })
    .add("wheelR_vel", TELEM_UNIT_RAD_S, 0.001f, [this] { return rightEncoder_.presentSpeed() / WHEEL_RADIUS_MM; })
    .add("pwmL", TELEM_UNIT_PWM, 1.0f, [this] { return leftMotor_.present(); })
    .add("pwmR", TELEM_UNIT_PWM, 1.0f, [this] { return rightMotor_.present(); })
    .add("vel_setpoint", TELEM_UNIT_M_S, 0.001f, [this] { return velOutput_.goalVelocity() / 1000.0f; })
    .add("vel_ramped", TELEM_UNIT_M_S, 0.001f, [this] { return velOutput_.currentVelocity() / 1000.0f; });

  // Head: the servos (actual and goal), + = counter-clockwise about the axis (pitch + = nose down). A positive
  // servo angle pitches the head nose up, but turns and rolls it counter-clockwise (checked 2026-12-01).
  reg.group("head")
    .add("pitch", TELEM_UNIT_RAD, 0.001f, [] { return -servoRel(SERVO_HEAD_PITCH, false) * D2R; })
    .add("heading", TELEM_UNIT_RAD, 0.001f, [] { return servoRel(SERVO_HEAD_HEADING, false) * D2R; })
    .add("roll", TELEM_UNIT_RAD, 0.001f, [] { return servoRel(SERVO_HEAD_ROLL, false) * D2R; })
    .add("pitch_goal", TELEM_UNIT_RAD, 0.001f, [] { return -servoRel(SERVO_HEAD_PITCH, true) * D2R; })
    .add("heading_goal", TELEM_UNIT_RAD, 0.001f, [] { return servoRel(SERVO_HEAD_HEADING, true) * D2R; })
    .add("roll_goal", TELEM_UNIT_RAD, 0.001f, [] { return servoRel(SERVO_HEAD_ROLL, true) * D2R; });

  // Controller internals. mode: DriveMode (0 off, 1 vel, 2 pos, 3 auto pos -- not the Simulator's numbering)
  reg.group("ctrl")
    .add("mode", TELEM_UNIT_NONE, 1.0f, [this] { return float(driveMode_); })
    .add("balance_out", TELEM_UNIT_MM_S, 0.1f, [this] {
      float err, errI, errD, control;
      balanceController_.getControlState(err, errI, errD, control);
      return control;
    })
    .add("rot_setpoint", TELEM_UNIT_RAD_S, 0.001f, [this] { return heading_.rateCommand(velOutput_.currentRotation()) * D2R; })
    .add("heading_err", TELEM_UNIT_RAD, 0.001f, [this] { return heading_.error() * D2R; })
    .add("gyro_bias", TELEM_UNIT_RAD_S, 0.0001f, [this] { return heading_.bias() * D2R; });
}
