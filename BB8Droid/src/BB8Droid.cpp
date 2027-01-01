#include "BB8Droid.h"
#include "BB8Config.h"
#include "BB8BattStatus.h"
#include "BB8Sound.h"
#include <SAMD_PWM.h>

static const char* REMOTE_STATE_KEY = "bbr.state";   // BBRemotes' stored state in bb::FlashStore


BB8 BB8::bb8;
BB8Params BB8::params_;

static float minPwmFreq = 200.0f;
static float maxPwmFreq = 500.0f;
static std::map<uint8_t, SAMD_PWM*> pwms;

static void configureTimers() {
  pwms[P_DRIVE_PWM] = new SAMD_PWM(P_DRIVE_PWM, minPwmFreq, 0);
  pwms[P_YAW_PWM] = new SAMD_PWM(P_YAW_PWM, minPwmFreq, 0);
  pwms[P_DRIVE_PWM]->setPWM();
  pwms[P_YAW_PWM]->setPWM();
}

static void customAnalogWrite(uint8_t pin, uint8_t dutycycle) {
  SAMD_PWM* pwm = pwms[pin];
  if(pwm == nullptr) {
    return;
  }
  float f = map(dutycycle, 0, 255, minPwmFreq, maxPwmFreq);
  pwm->setPWM(pin, f, map(dutycycle, 0, 255, 0.0, 100.0));
}


#if BB8_AUTOTUNE
#define BB8_AUTOTUNE_HELP "\r\n        autotune drive|balance [<share>]|roll|stop|status  Autotune; balance keeps <share> of the goal speed (default 0.8). Values are proposals: store keeps them"
#else
#define BB8_AUTOTUNE_HELP ""
#endif

BB8::BB8(): 
    imu_(),
    driveMotor_(P_DRIVE_A, P_DRIVE_B, P_DRIVE_PWM, P_DRIVE_EN),
    yawMotor_(P_YAW_A, P_YAW_B, P_YAW_PWM, P_YAW_EN),
    driveEncoder_(P_DRIVEENC_A, P_DRIVEENC_B, bb::Encoder::INPUT_SPEED, bb::Encoder::UNIT_MILLIMETERS),
    balanceInput_(imu_, IMUControlInput::IMU_PITCH),
    rollInput_(imu_, IMUControlInput::IMU_ROLL, false),
    rollOutput_(BODY_ROLL_SERVO, 0, Servos::CONTROL_POSITION),
    driveController_(driveEncoder_, driveMotor_),
    balanceController_(balanceInput_, driveController_),
    rollController_(rollInput_, rollOutput_, imu_),
    posControlInput_(driveEncoder_),
    posControlOutput_(balanceController_),
    autoPosController_(posControlInput_, posControlOutput_),
    posController_(posControlInput_, posControlOutput_),
    statusPixels_(3, P_STATUS_NEOPIXEL, NEO_GRB+NEO_KHZ800)
{
  name_ = "bb8";
  description_ = "BB8 Main System";
  help_ = "BB8 Main System\r\n"
          "Available commands:\r\n"
          "        status                          Print status\r\n"
          "        running_status on|off           Continuously print status\r\n"
          "        play_sound <folder> <num>       Play sound\r\n"
          "        calibrate                       Calibrate gyro\r\n"
          "        drive pwm|speed|position <val>  Set drive motor setpoint\r\n"
          "        estop [reset]                   Show whether the E-stop is latched, or clear it\r\n"
          "        mode off|roll|speed|speed_roll|pos|kiosk|calib  Set drive mode\r\n"
          "        set_pixel <num> <r> <g> <b>     Set Neopixel <num> (1-3) to rgb color"
          BB8_AUTOTUNE_HELP;
  started_ = false;
  operationStatus_ = RES_SUBSYS_NOT_STARTED;

  statusPixels_.begin();
  statusPixels_.setBrightness(2);
  statusPixels_.show();

  setLED(LED_STATUS, WHITE);
  setLED(LED_COMM, OFF);
  setLED(LED_DRIVE, OFF);
  commLEDOn_ = false;
  receiver_ = nullptr;
  remTurn_ = remVel_ = remP_ = remR_ = remH_ = remHeadCtl_ = 0;
  commOK_ = false;
  driveBtnPressed_[0] = driveBtnPressed_[1] = false;
  msSinceDriveInput_ = 0;
  velGoal_ = velRamped_ = accelCmdFilt_ = speedErr_ = 0;
}

Result BB8::initialize(Uart* remoteUart) {
  // Parameters: served to Monaco Deck and the remotes by BBRemotes, saved on their "save" (or the console's
  // store) to flash. Loaded before the controllers are set up from them (start(), setControlParameters()).
  registerParameters();
  bb::FlashStore::store.begin();
  bb::rmt::ParameterRegistry& registry = bb::rmt::ParameterRegistry::global();
  registry.setStorageFunctions(
    [](const std::string& key, void* data, size_t maxSize) { return bb::FlashStore::store.read(key.c_str(), data, maxSize); },
    [](const std::string& key, const void* data, size_t size) { return bb::FlashStore::store.write(key.c_str(), data, size); });
  registry.load();
  registry.setChangeCallback([this](bb::rmt::ParameterGroup&, bb::rmt::Parameter&, bb::rmt::Parameter::Source) {
    applyParameters();
  });

  configureTimers();
  driveMotor_.setCustomAnalogWrite(&customAnalogWrite);

  driveController_.setAutoUpdate(false);
  //driveController_.setDebug(true);
  balanceController_.setAutoUpdate(false);
  // Ramp must be 0: the balance goal is set every cycle (dome pitch compensation), and with a ramp
  // setGoal() resets the internal setpoint to the present pitch each time. Speed ramp: drive_accel_max.
  balanceController_.setRamp(0);
  //balanceController_.setDebug(true);
  rollController_.setAutoUpdate(false);
  rollController_.setControlOffset(0.0);
  rollController_.setRollGoal(0.0);
  rollController_.setGoal(0.0);

  // Monaco over XBee (or UDP, BB8_RADIO_WIFI). Input names and default mixes as in the BB-8 simulation (BBDroids Simulator, plugins/bb8)
  // and D-O: axes 0-4 are the primary remote's stick and pots, 13 and 15 its buttons; SECONDARY_ADD + n the
  // secondary remote's.
#if BB8_RADIO_WIFI
  (void)remoteUart;
  // Monaco over UDP needs the network up: the Wi-Fi server brings it up (BB8WifiSecrets.h); main.cpp initializes
  // it before the droid.
  MUDPProtocol::setNetworkSetupCallback([](MUDPProtocol&) {
    return WifiServer::server.start(Console::console.serialStream()) == RES_OK;
  });
  protocol_.init("BB8Droid");
#else
  protocol_.init("BB8Droid", DEFAULT_RCHAN, DEFAULT_RPAN, remoteUart);
#endif
  protocol_.setBuilderId(BUILDER_ID);
  protocol_.setStationId(DROID_ID);
  protocol_.setDroidType(bb::rmt::DROID_TYPE_BALANCING_2AXIS); // goes out in discovery and with the model query
  protocol_.setModelName("BB8");                       // Monaco Deck loads BB8/model.urdf
  receiver_ = protocol_.createReceiver();
  if(receiver_ == nullptr) {
    bb::printf("Could not create receiver\n");
    return RES_SUBSYS_HW_DEPENDENCY_MISSING;
  }

  uint8_t turnInput = receiver_->addInput("turn", remTurn_);        // body lean
  uint8_t velInput = receiver_->addInput("vel", remVel_);
  uint8_t headPInput = receiver_->addInput("headP", remP_);         // dome, while headAnneal is held
  uint8_t headRInput = receiver_->addInput("headR", remR_);
  uint8_t headHInput = receiver_->addInput("headH", remH_);
  uint8_t headCtlInput = receiver_->addInput("headAnneal", remHeadCtl_); // held: the dome follows; released: back to center
  uint8_t primDMI = receiver_->addInput("drvVel", [this](float v) { driveButtonCB(v, true); });
  uint8_t secDMI = receiver_->addInput("drvPos", [this](float v) { driveButtonCB(v, false); });

  receiver_->setMix(turnInput, AxisMix(0, INTERP_LIN_CENTERED));
  receiver_->setMix(velInput, AxisMix(1, INTERP_LIN_CENTERED));
  receiver_->setMix(headPInput, AxisMix(bb::rmt::AXIS_ROT_P, INTERP_LIN_CENTERED));
  receiver_->setMix(headRInput, AxisMix(bb::rmt::AXIS_ROT_R, INTERP_LIN_CENTERED));
  receiver_->setMix(headHInput, AxisMix(4, INTERP_LIN_CENTERED));
  receiver_->setMix(headCtlInput, AxisMix(13, INTERP_LIN_POSITIVE));
  receiver_->setMix(primDMI, AxisMix(15, INTERP_LIN_POSITIVE));
  receiver_->setMix(secDMI, AxisMix(15+SECONDARY_ADD, INTERP_LIN_POSITIVE));

  // After an E-stop or a lost link the stick must be centred once. The library only does this by itself for the
  // standard input names ("Speed", "TurnRate").
  receiver_->setRequiresNeutralToArm(turnInput, true);
  receiver_->setRequiresNeutralToArm(velInput, true);
  receiver_->setEstopCallback([this]() { estopCB(); });

  protocol_.setCommTimeoutWatchdog(0.5, [this](Protocol* p, float s) { commTimeoutCB(p, s); });
  receiver_->setDataFinishedCallback([this](const NodeAddr& addr, uint8_t seqnum) { dataFinishedCB(addr, seqnum); });

  // Pairing, mixes (also those changed from a remote) and the channel survive restarts, not uploads (an upload
  // erases the MKR's flash). A state of another size (a BBRemotes update changed it) isn't loaded.
  protocol_.setStorageFunctions(
    [](void* data, size_t size) { return bb::FlashStore::store.read(REMOTE_STATE_KEY, data, size) == int(size); },
    [](const void* data, size_t size) { return bb::FlashStore::store.write(REMOTE_STATE_KEY, data, size); });
  protocol_.restore();

  return Subsystem::initialize();
}

Result BB8::start(ConsoleStream *stream) {
  started_ = true;
  runningStatus_ = false;
  operationStatus_ = RES_OK;
  mode_ = MODE_SPEED_ROLL_CONTROL;

  imu_.begin(IMU_ADDR);
  imu_.setRotationAroundZ(bb::IMU::ROTATE_90);

  BB8BattStatus::batt.begin();

  operationStatus_ = selfTest();

  driveMode_ = DRIVE_OFF;
  maxRollLoad_ = 0;

  pwmControl_ = false;
  driveMotor_.set(0.0f);
  driveEncoder_.setMillimetersPerTick(BODY_CIRCUMFERENCE / DRIVE_MOTOR_TICKS_PER_TURN);
  driveMotor_.setReverse(true);
  driveMotor_.setEnabled(true);

  if (!bb::Servos::servos.isStarted()) {
    if (bb::Servos::servos.start(stream) != RES_OK) {
      return RES_SUBSYS_HW_DEPENDENCY_MISSING;
    }
  }

  setControlParameters();
  annealH_ = annealP_ = annealR_ = 0;
  remotePSlewed_ = remoteRSlewed_ = 0;

  // Offsets, ranges, profiles and the roll servo's mode (current limit) from the parameters: Servos::start() set
  // every servo to plain position mode, and nothing else applies them at boot.
  setServoParameters();
  bb::Servos::servos.switchTorque(bb::Servos::ID_ALL, true);

  return RES_OK;
}

Result BB8::stop(ConsoleStream *stream) {
  (void)stream;
  started_ = false;
  operationStatus_ = RES_SUBSYS_NOT_STARTED;

  // step() is no longer called once stopped, so nothing would update the motor or servos anymore -
  // make sure we don't leave the drive running at its last PWM.
  switchDrive(DRIVE_OFF);
  driveMotor_.set(0);
  driveMotor_.setEnabled(false);
  if(bb::Servos::servos.isStarted()) {
    bb::Servos::servos.switchTorque(DOME_HEADING_SERVO, false);
    bb::Servos::servos.switchTorque(DOME_ROLL_SERVO, false);
    bb::Servos::servos.switchTorque(DOME_PITCH_SERVO, false);
    bb::Servos::servos.switchTorque(BODY_ROLL_SERVO, false);
  }
  return RES_OK;
}

Result BB8::step() {
  static int stepcount = 0;
  Runloop::runloop.excuseOverrun();

  protocol_.step();               // receives the remotes' inputs (callbacks, rem* values)
  bb::FlashStore::store.step();   // writes changes to flash shortly after the last one

  imu_.update();

  driveEncoder_.update();

  stepcount++;
  if (stepcount == 1 && BB8BattStatus::batt.available(BB8BattStatus::BATT_1)) BB8BattStatus::batt.updateVoltage(BB8BattStatus::BATT_1);
  if (stepcount == 2 && BB8BattStatus::batt.available(BB8BattStatus::BATT_1)) BB8BattStatus::batt.updateCurrent(BB8BattStatus::BATT_1);
  if (stepcount == 3 && BB8BattStatus::batt.available(BB8BattStatus::BATT_2)) BB8BattStatus::batt.updateVoltage(BB8BattStatus::BATT_2);
  if (stepcount == 4 && BB8BattStatus::batt.available(BB8BattStatus::BATT_2)) BB8BattStatus::batt.updateCurrent(BB8BattStatus::BATT_2);
  if (stepcount == 100) stepcount = 0;

  Result res;
  res = stepDriveMotor();
  if (res != RES_OK) {
    Console::console.printfBroadcast("stepDriveMotor() failed!\n");
    return res;
  }

  res = stepRollMotor();
  if (res != RES_OK) {
    Console::console.printfBroadcast("stepRollMotor() failed!\n");
    return res;
  }
  res = stepDome();
  if (res != RES_OK) {
    Console::console.printfBroadcast("stepDome() failed!\n");
    return res;
  }

  if (runningStatus_) {
    printCurrentSystemStatus();
    Console::console.printfBroadcast("\r");
  }

  return RES_OK;
}

bb::Result BB8::stepIfNotStarted() {
  protocol_.step();               // pairing and parameters work without a started droid, too
  bb::FlashStore::store.step();
  if(imu_.available()) imu_.update();
#if 0
  leftEncoder_.update();
  rightEncoder_.update();
  if((Runloop::runloop.getSequenceNumber() % 4) == 0) {
    fillAndSendStatePacket();
  }
  if((Runloop::runloop.getSequenceNumber() % 100) == 0 && DOBattStatus::batt.available()) {
    DOBattStatus::batt.updateVoltage();
    DOBattStatus::batt.updateCurrent();
  }
#endif
  return RES_OK;
}


Result BB8::stepDriveMotor() {
  if(estopLatched()) {
    driveMotor_.brake(255);   // set(0) would let the ball roll
    return RES_OK;
  }

#if BB8_AUTOTUNE
  if(autotuneActive_) stepAutotune();   // may stop itself (done, aborted)
#endif
  stepRemoteInput();

  float dt = Runloop::runloop.cycleTimeSeconds();

  if(driveMode_ == DRIVE_OFF) {
    driveMotor_.set(0);
    velRamped_ = accelCmdFilt_ = speedErr_ = 0;
    return RES_OK;
  }

  // Position modes: the position controller sets the speed setpoint (balance controller offset) for this cycle.
  if(driveMode_ == DRIVE_POS) posController_.update();
  else if(driveMode_ == DRIVE_AUTO_POS) autoPosController_.update();

  // Speed setpoint ramp and commanded acceleration (pure feedforward from the remote, no IMU involved).
  float aCmd = 0;
  if(driveMode_ == DRIVE_VEL) {
    float velPrev = velRamped_;
    // Braking (setpoint shrinking towards or through zero) uses drive_decel_max if set (sim/README.md, 6.5).
    bool braking = fabs(velGoal_) < fabs(velRamped_) || velGoal_ * velRamped_ < 0;
    float rampMax = (braking && params_.driveDecelMax > 0) ? params_.driveDecelMax : params_.driveAccelMax;
    if(rampMax > 0) {
      float m = rampMax * dt;
      velRamped_ += constrain(velGoal_ - velRamped_, -m, m);
    } else {
      velRamped_ = velGoal_;
    }
    if(dt > 0) aCmd = (velRamped_ - velPrev) / dt / 1000.0f; // m/s^2
    balanceController_.setControlOffset(velRamped_);
  } else {
    velRamped_ = balanceController_.controlOffset();
  }
  float alpha = (params_.domeAccelTau > dt) ? dt / params_.domeAccelTau : 1.0f;
  accelCmdFilt_ += (aCmd - accelCmdFilt_) * alpha;
  // How far the droid lags behind the ramped setpoint (D-O's accelSP), for fa_dome_sp_accel.
  speedErr_ = balanceController_.controlOffset() - driveEncoder_.presentSpeed();

  // Dome pitch compensation: shift the balance setpoint to the pendulum pitch that keeps the
  // combined CoM in place for the measured dome pitch, so moving the head does not make the droid drive.
  balanceController_.setGoal(params_.faDomePitchToWeight * domePitchAngle());

  balanceController_.update();
  driveController_.update();
  return RES_OK;
}

float BB8::domeRollAngle() {
  // Measured (not commanded) dome roll, so the counterweight follows the dome's
  // real motion including servo lag and external pushes. Degrees around the
  // sphere center, relative to the frame.
  if(!servosOK_ || !Servos::servos.isStarted()) return 0.0f;
  float servoDeg = Servos::servos.presentPos(DOME_ROLL_SERVO) - params_.domeRollOffset - 180.0f;
  return servoDeg / DOME_ROLL_REDUCTION;
}

float BB8::domePitchAngle() {
  // Measured dome pitch around the sphere center, relative to the frame. With domeCompRemoteOnly,
  // the automatic feedforward share (speed and acceleration) is subtracted, so only the remote
  // head command is compensated - otherwise the compensation would fight acceleration and braking.
  if(!servosOK_ || !Servos::servos.isStarted()) return 0.0f;
  float servoDeg = Servos::servos.presentPos(DOME_PITCH_SERVO) - params_.domePitchOffset - 180.0f;
  if(params_.domeCompRemoteOnly) {
    float autoShare = params_.faSpeedSPToDome*balanceController_.controlOffset() + params_.faAccelToDome*DOME_PITCH_REDUCTION*accelCmdFilt_
                    + params_.faDomeSPAccel*speedErr_;
    // The servo can only realize the automatic share up to its range. Subtracting more would make a head
    // that sits at its limit look like a remote "head back" command, and fa_dome_pitch_to_weight would then
    // push the pendulum further forward during strong acceleration (sim/README.md, section 6.4).
    autoShare = constrain(autoShare, -params_.domePitchRange*DOME_PITCH_REDUCTION, params_.domePitchRange*DOME_PITCH_REDUCTION);
    servoDeg -= autoShare;
  }
  return servoDeg / DOME_PITCH_REDUCTION;
}

Result BB8::stepRollMotor() {
  if(bb::Servos::servos.isStarted() && bb::Servos::servos.operationStatus() == RES_OK) stepRollTemperature();
  if(estopLatched()) return RES_OK;   // the servo holds its last position

  // Counterweight tilt that keeps the combined CoM in place when the dome moves sideways.
  float headTilt = params_.faDomeRollToWeight * domeRollAngle();

  if(params_.rollDirect) {
    Servos::servos.setGoalPos(BODY_ROLL_SERVO, (rollController_.rawGoal() + headTilt) * params_.bodyRollReduction + 180.0);
  } else {
    // Speed-dependent pendulum range (roll_range_speed): software limit only, no servo traffic.
    float r = params_.bodyRollRange * params_.bodyRollReduction * rollSpeedScale();
    Servos::servos.setRange(BODY_ROLL_SERVO, 180 - r, 180 + r);
    rollController_.setHeadCompensation(headTilt);
    // Measured speed (not the setpoint): when braking, the setpoint drops before the droid slows down.
    rollController_.setSpeed(driveEncoder_.presentSpeed());
    rollController_.update();
  }
  float load = Servos::servos.load(BODY_ROLL_SERVO);
  if(load > maxRollLoad_) maxRollLoad_ = load;
  return RES_OK;
}

Result BB8::stepDome() {
  if(estopLatched()) return RES_OK;   // the servos hold their last position

  float p, r, h, dr, dp, dh, ax, ay, az;
  imu_.getFilteredPRH(p, r, h);
  imu_.getAccelMeasurement(ax, ay, az);
  imu_.getGyroMeasurement(dp, dr, dh);

  LOG(LOG_DEBUG, "R:%f P:%f H:%f AX:%f AY:%f AZ:%f DR:%f DP:%f DH:%f\n", r, p, h, ax, ay, az, dr, dp, dh);

  // Dome pitch feedforward from the (ramped) speed setpoint and the commanded acceleration only -
  // deliberately not from the IMU, which would close a loop via head reaction and pitch.
  // Slew limit on the remote share of dome pitch and roll (pure feedforward on the stick signal, no IMU):
  // a sharp head stick move otherwise shears the dome off its magnets (sim/README.md, 6.6).
  if(params_.domeRemoteRate > 0) {
    float dt = Runloop::runloop.cycleTimeSeconds();
    float mP = params_.domeRemoteRate * DOME_PITCH_REDUCTION * dt, mR = params_.domeRemoteRate * DOME_ROLL_REDUCTION * dt;
    remotePSlewed_ += constrain(remoteP_ - remotePSlewed_, -mP, mP);
    remoteRSlewed_ += constrain(remoteR_ - remoteRSlewed_, -mR, mR);
  } else {
    remotePSlewed_ = remoteP_;
    remoteRSlewed_ = remoteR_;
  }

  float domePitch = 180 + remotePSlewed_ + params_.faSpeedSPToDome*balanceController_.controlOffset()
                        + params_.faAccelToDome*DOME_PITCH_REDUCTION*accelCmdFilt_ + params_.faDomeSPAccel*speedErr_;
  float domeRoll = 180 + remoteRSlewed_ + params_.faRollSPToDome*rollController_.rawGoal();
  float domeHeading = 180 + remoteH_;

  if(servosOK_) {
    bb::Servos::servos.setGoalPos(DOME_PITCH_SERVO, domePitch);
    bb::Servos::servos.setGoalPos(DOME_HEADING_SERVO, domeHeading);
    bb::Servos::servos.setGoalPos(DOME_ROLL_SERVO, domeRoll);
  }
  
  // headAnneal held: the dome follows the remote (+-1 = +-180 servo degrees), and the speed at which it returns
  // to center once released is set from where it is. Released (or the remote lost): back to center after
  // fa_dome_anneal_delay, within fa_dome_anneal_time.
  bool headHeld = commOK_ && remHeadCtl_ > 0.5f;
  if(headHeld) {
    remoteR_ = remR_ * 180.0f;
    remoteP_ = remP_ * 180.0f;
    remoteH_ = remH_ * 180.0f;
    annealR_ = fabs(remoteR_ / (params_.faDomeAnnealTime / bb::Runloop::runloop.cycleTimeSeconds()));
    annealP_ = fabs(remoteP_ / (params_.faDomeAnnealTime / bb::Runloop::runloop.cycleTimeSeconds()));
    annealH_ = fabs(remoteH_ / (params_.faDomeAnnealTime / bb::Runloop::runloop.cycleTimeSeconds()));
  }

  if(!headHeld && (float(millis())/1000.0f > annealTime_ + params_.faDomeAnnealDelay)) {
    if(remoteP_ > 0.5) {
      remoteP_ -= annealP_;
      if(remoteP_ < 0) remoteP_ = 0;
    } else if(remoteP_ < -0.5) {
      remoteP_ += annealP_;
      if(remoteP_ > 0) remoteP_ = 0;
    } else remoteP_ = 0;

    if(remoteH_ > 0.5) {
      remoteH_ -= annealH_;
      if(remoteH_ < 0) remoteH_ = 0;
    } else if(remoteH_ < -0.5) {
      remoteH_ += annealH_;
      if(remoteH_ > 0) remoteH_ = 0;
    } else remoteH_ = 0;

    if(remoteR_ > 0.5) {
      remoteR_ -= annealR_;
      if(remoteR_ < 0) remoteR_ = 0;
    } else if(remoteR_ < -0.5) {
      remoteR_ += annealR_;
      if(remoteR_ > 0) remoteR_ = 0;
    } else remoteR_ = 0;
  } else if(headHeld) {
    annealTime_ = float(millis()) / 1000.0f;
  }

  return RES_OK;
}

Result BB8::setMode(BB8::Mode mode) {
  if (mode_ == mode) return RES_OK;
  Mode oldMode = mode_;
  mode_ = mode;

  if (mode_ == MODE_OFF) {
    switchDrive(DRIVE_OFF);
    bb::Servos::servos.switchTorque(DOME_HEADING_SERVO, false);
    bb::Servos::servos.switchTorque(DOME_ROLL_SERVO, false);
    bb::Servos::servos.switchTorque(DOME_PITCH_SERVO, false);
    bb::Servos::servos.switchTorque(BODY_ROLL_SERVO, false);
  } else if (oldMode == MODE_OFF) {
    bb::Servos::servos.switchTorque(DOME_HEADING_SERVO, true);
    bb::Servos::servos.switchTorque(DOME_ROLL_SERVO, true);
    bb::Servos::servos.switchTorque(DOME_PITCH_SERVO, true);
    bb::Servos::servos.switchTorque(BODY_ROLL_SERVO, true);
  }

  driveController_.reset();

  return RES_OK;
}

// A parameter changed (from a remote, Monaco Deck or the console)
void BB8::applyParameters() {
  setControlParameters();
  if(bb::Servos::servos.isStarted()) setServoParameters();
}

void BB8::setControlParameters() {
  driveEncoder_.setMillimetersPerTick(BODY_CIRCUMFERENCE / DRIVE_MOTOR_TICKS_PER_TURN);
  driveEncoder_.setMode(bb::Encoder::INPUT_SPEED);
  driveEncoder_.setUnit(bb::Encoder::UNIT_MILLIMETERS);

  driveController_.setControlParameters(params_.driveSpeedKp, params_.driveSpeedKi, params_.driveSpeedKd);
  // Bound the I share (ki*errI) to drive_speed_imax PWM, not the raw I error. With the old fixed
  // bound of 255 on errI, the I share was limited to ki*255 = 51 PWM, capping the top speed.
  if(params_.driveSpeedKi > 0) {
    // PIDController multiplies the whole control term by input_.controlGain(), which for the encoder in
    // UNIT_MILLIMETERS is 1/mmPerTick (~3.0), so that factor has to go into the bound as well.
    float errIMax = params_.driveSpeedIMax / (params_.driveSpeedKi * driveEncoder_.controlGain());
    driveController_.setIBounds(-errIMax, errIMax);
  } else {
    driveController_.setIBounds(0, 0);
  }
  driveController_.reset();

  balanceController_.setControlParameters(params_.balKp, params_.balKi, params_.balKd);
  balanceController_.setRamp(0);
  balanceController_.reset();

  rollController_.setRollDebug(params_.rollDebug);
  rollController_.setOutputMapping(params_.bodyRollReduction, 180.0); // same mapping as roll_direct
  rollController_.setRollParameters(params_.rollKp, params_.rollKi, params_.rollKd, params_.rollKff);
  rollController_.setReturnParameters(params_.rollIBleedTau, params_.rollReturnWindow);
  rollController_.setKdSpeedScheduling(params_.rollKdSpeed);
  rollController_.setShaper(params_.rollShaper, params_.rollShaperT);
  rollController_.setIBounds(-params_.rollIMax, params_.rollIMax);
  rollController_.setInhibit(params_.rollInhibit);
  rollController_.setControlUnbounded();
  rollController_.setRamp(0.0);
  rollController_.reset();

  autoPosController_.setControlParameters(params_.autoPosKp, params_.autoPosKi, params_.autoPosKd);
  posController_.setControlParameters(params_.posKp, params_.posKi, params_.posKd);
  // Position controllers output a speed setpoint in mm/s: bound it to drive_speed_max, and bound the I share
  // to the same, so a large position error (droid pushed away) does not command a dash or wind up.
  for(bb::PIDController* pc: {&autoPosController_, &posController_}) {
    pc->setAutoUpdate(false);
    pc->setControlBounds(-params_.driveSpeedMax, params_.driveSpeedMax);
  }
  if(params_.autoPosKi > 0) autoPosController_.setIBounds(-params_.driveSpeedMax/params_.autoPosKi, params_.driveSpeedMax/params_.autoPosKi);
  else autoPosController_.setIUnbounded();
  if(params_.posKi > 0) posController_.setIBounds(-params_.driveSpeedMax/params_.posKi, params_.driveSpeedMax/params_.posKi);
  else posController_.setIUnbounded();
}

void BB8::setServoParameters() {
  bb::Servos::servos.setOffset(BODY_ROLL_SERVO, params_.bodyRollOffset);
  bb::Servos::servos.setRange(BODY_ROLL_SERVO, 180-(params_.bodyRollRange*params_.bodyRollReduction), 180+(params_.bodyRollRange*params_.bodyRollReduction));
  bb::Servos::servos.setProfileVelocity(BODY_ROLL_SERVO, params_.bodyRollVel);
  bb::Servos::servos.setProfileAcceleration(BODY_ROLL_SERVO, params_.bodyRollAccel);
  bb::Servos::servos.setInverted(BODY_ROLL_SERVO, params_.bodyRollServoReverse);
  bb::Servos::servos.setPIDValues(BODY_ROLL_SERVO, uint16_t(params_.bodyRollSrvKp), uint16_t(params_.bodyRollSrvKi), 0);
  if(params_.bodyRollCurMax > 0) {
    // Current-limited position mode: above body_roll_cur_max the servo gives way instead of tripping its overload
    // shutdown. Overheating and electrical shock still switch it off.
    rollCurApplied_ = rollCurLimit();
    bb::Servos::servos.setGoalCur(BODY_ROLL_SERVO, rollCurApplied_);
    bb::Servos::servos.setControlMode(BODY_ROLL_SERVO, bb::Servos::CONTROL_CURRENT_POSITION);
    bb::Servos::servos.setShutdownMask(BODY_ROLL_SERVO, 0x14);
  } else {
    bb::Servos::servos.setControlMode(BODY_ROLL_SERVO, bb::Servos::CONTROL_POSITION);
    bb::Servos::servos.setShutdownMask(BODY_ROLL_SERVO, 0x34);
  }

  bb::Servos::servos.setOffset(DOME_PITCH_SERVO, params_.domePitchOffset);
  bb::Servos::servos.setRange(DOME_PITCH_SERVO, 180-params_.domePitchRange*DOME_PITCH_REDUCTION, 180+params_.domePitchRange*DOME_PITCH_REDUCTION); // range is at the dome
  bb::Servos::servos.setProfileVelocity(DOME_PITCH_SERVO, params_.domePitchVel);
  bb::Servos::servos.setInverted(DOME_PITCH_SERVO, params_.domePitchServoReverse);

  bb::Servos::servos.setOffset(DOME_HEADING_SERVO, params_.domeHeadingOffset);
  bb::Servos::servos.setRange(DOME_HEADING_SERVO, 180-params_.domeHeadingRange, 180+params_.domeHeadingRange);
  bb::Servos::servos.setProfileVelocity(DOME_HEADING_SERVO, params_.domeHeadingVel);
  bb::Servos::servos.setInverted(DOME_HEADING_SERVO, params_.domeHeadingServoReverse);

  bb::Servos::servos.setOffset(DOME_ROLL_SERVO, params_.domeRollOffset);
  bb::Servos::servos.setRange(DOME_ROLL_SERVO, 180-params_.domeRollRange*DOME_ROLL_REDUCTION, 180+params_.domeRollRange*DOME_ROLL_REDUCTION); // range is at the dome
  bb::Servos::servos.setProfileVelocity(DOME_ROLL_SERVO, params_.domeRollVel);
  bb::Servos::servos.setInverted(DOME_ROLL_SERVO, params_.domeRollServoReverse);
}

Result BB8::selfTest(ConsoleStream *stream) {
  Runloop::runloop.excuseOverrun();

  Console::console.printfBroadcast("BB8 Self Test\n=============\n");

  bb::printf("Servos\n");
  Result res = servoTest(stream);
  if(res != RES_OK) {
    bb::printf("Servo test failed.\n");
    return res;
  }

  float p, r, h;
  if(imu_.available() == false) {
    Console::console.printfBroadcast("Critical error: IMU not available!\n");
    return bb::RES_SUBSYS_HW_DEPENDENCY_MISSING;
  }
  for(unsigned int i=0; i<100; i++) {
    imu_.update(true);
  }
  imu_.getFilteredPRH(p, r, h);
  if(fabs(p) > 5 || fabs(r) > 5) {
    LOG(LOG_FATAL, "Fatal: Droid not upright (pitch %.2f, roll %.2f)!\n", p, r);
    //return bb::RES_SUBSYS_HW_DEPENDENCY_MISSING;
  }
  LOG(LOG_INFO, "IMU OK. Pitch %.2f, Roll %.2f.\n", p, r);

  if(BB8BattStatus::batt.available(BB8BattStatus::BATT_1) == false) {
    Console::console.printfBroadcast("Critical error: Battery monitor not available!\n");
    return bb::RES_SUBSYS_HW_DEPENDENCY_MISSING;
  }
  BB8BattStatus::batt.updateVoltage();
  BB8BattStatus::batt.updateCurrent();
  Console::console.printfBroadcast("Battery monitor OK. Battery 1: %fV %fmA Battery 2: %fV %fmA\n", 
                                   BB8BattStatus::batt.voltage(BB8BattStatus::BATT_1), BB8BattStatus::batt.current(BB8BattStatus::BATT_1),
                                   BB8BattStatus::batt.voltage(BB8BattStatus::BATT_2), BB8BattStatus::batt.current(BB8BattStatus::BATT_2));

  return motorTest(stream);
}

BB8::RampResult BB8::rampMotor(bb::DCMotor& mot, float sign, bool yaw, float target) {
  RampResult res = {-1, 0, 0, 0, false};
  BB8BattStatus::batt.updateCurrent();
  float mAAtRest = BB8BattStatus::batt.current(BB8BattStatus::BATT_BOTH);
  driveEncoder_.update();
  float pos0 = driveEncoder_.presentPosition();
  float angle = 0;
  unsigned long last = micros();
  float pwm;
  for(pwm = ST_MOTOR_MIN_PWM; pwm <= ST_MOTOR_MAX_PWM; pwm += 1) {
    mot.set(sign * pwm);
    delay(10);
    unsigned long now = micros();
    float dt = (now - last) / 1e6f;
    last = now;
    BB8BattStatus::batt.updateCurrent();
    float mA = BB8BattStatus::batt.current(BB8BattStatus::BATT_BOTH) - mAAtRest;
    if(mA > res.peakMA) res.peakMA = mA;
    if(yaw) {
      float dp, dr, dh;
      imu_.update();
      if(imu_.getGyroMeasurement(dp, dr, dh)) angle += dh * dt;
      res.moved = angle;
    } else {
      driveEncoder_.update();
      res.moved = driveEncoder_.presentPosition() - pos0;
    }
    if(res.startPwm < 0 && fabsf(res.moved) > target * 0.1f) res.startPwm = pwm;
    if(fabsf(res.moved) >= target) break;
    if(mA > ST_ABORT_MILLIAMPS) { res.blocked = true; break; }
  }
  mot.set(0);
  res.endPwm = pwm > ST_MOTOR_MAX_PWM ? ST_MOTOR_MAX_PWM : pwm;
  delay(300);   // let it come to rest before the next ramp
  return res;
}

void BB8::rampTest(bool yaw, int maxPwm, ConsoleStream *stream) {
  Runloop::runloop.excuseOverrun();
  bb::DCMotor& mot = yaw ? yawMotor_ : driveMotor_;
  mot.setEnabled(true);
  BB8BattStatus::batt.updateCurrent();
  float mA0 = BB8BattStatus::batt.current(BB8BattStatus::BATT_BOTH);
  driveEncoder_.update();
  float pos0 = driveEncoder_.presentPosition(), angle = 0;
  stream->printf("Ramp %s motor 0 -> %d -> 0 (20 ms per PWM step). PWM, encoder mm, gyro yaw deg, current mA above start:\n",
                 yaw ? "yaw" : "drive", maxPwm);
  unsigned long last = micros();
  for(int i = 0; i <= 2 * maxPwm; i++) {
    int pwm = i <= maxPwm ? i : 2 * maxPwm - i;
    mot.set(pwm);
    delay(20);
    unsigned long now = micros();
    float dt = (now - last) / 1e6f; last = now;
    float dp, dr, dh;
    imu_.update();
    if(imu_.getGyroMeasurement(dp, dr, dh)) angle += dh * dt;
    driveEncoder_.update();
    if(i % 10 == 0) {
      BB8BattStatus::batt.updateCurrent();
      stream->printf("%4d %8.1f %7.1f %7.0f\n", pwm, driveEncoder_.presentPosition() - pos0, angle,
                     BB8BattStatus::batt.current(BB8BattStatus::BATT_BOTH) - mA0);
    }
  }
  mot.set(0);
  if(yaw) mot.setEnabled(false);
  stream->printf("Ramp done.\n");
}

Result BB8::motorTest(ConsoleStream *stream) {
  (void)stream;
  BB8BattStatus::batt.updateVoltage();
  float v = BB8BattStatus::batt.voltage(BB8BattStatus::BATT_1);
  if(v < ST_MOTOR_MIN_VOLTAGE) {
    Console::console.printfBroadcast("Motor test skipped: battery 1 at %.1fV, no motor power.\n", v);
    return RES_OK;
  }
  Result result = RES_OK;

  // Drive motor: forward until the encoder has seen ST_DRIVE_DISTANCE, then back
  driveMotor_.setEnabled(true);
  RampResult fwd = rampMotor(driveMotor_, 1, false, ST_DRIVE_DISTANCE);
  RampResult back = rampMotor(driveMotor_, -1, false, ST_DRIVE_DISTANCE);
  Console::console.printfBroadcast("Drive motor: forward %.0f mm (moved from PWM %.0f, ramp ended at %.0f), back %.0f mm (from PWM %.0f, ended at %.0f), peak current %.0f / %.0f mA above rest.\n",
    fwd.moved, fwd.startPwm, fwd.endPwm, back.moved, back.startPwm, back.endPwm, fwd.peakMA, back.peakMA);
  if(fwd.blocked || back.blocked) {
    Console::console.printfBroadcast("Drive motor: current over %.0f mA: blocked?\n", ST_ABORT_MILLIAMPS);
    result = RES_SUBSYS_HW_DEPENDENCY_MISSING;
  } else if(fabsf(fwd.moved) < ST_DRIVE_DISTANCE * 0.5f || fabsf(back.moved) < ST_DRIVE_DISTANCE * 0.5f) {
    float peak = fwd.peakMA > back.peakMA ? fwd.peakMA : back.peakMA;
    Console::console.printfBroadcast(peak > 300 ? "Drive motor: draws current but no encoder ticks: encoder not connected?\n"
                                                : "Drive motor: no encoder ticks and hardly any current: motor not powered or not connected?\n");
    result = RES_SUBSYS_HW_DEPENDENCY_MISSING;
  } else if(fwd.moved < 0 && back.moved > 0) {
    Console::console.printfBroadcast("Drive motor: encoder counts backwards: motor or encoder reversed.\n");
    result = RES_SUBSYS_HW_DEPENDENCY_MISSING;
  } else {
    Console::console.printfBroadcast("Drive motor OK.\n");
  }

  // Yaw motor: no encoder, the gyro has to see the rotation
  yawMotor_.setEnabled(true);
  RampResult left = rampMotor(yawMotor_, 1, true, ST_YAW_ANGLE);
  RampResult right = rampMotor(yawMotor_, -1, true, ST_YAW_ANGLE);
  yawMotor_.setEnabled(false);
  Console::console.printfBroadcast("Yaw motor: +PWM %.1f deg (moved from PWM %.0f, ramp ended at %.0f), -PWM %.1f deg (from PWM %.0f, ended at %.0f), peak current %.0f / %.0f mA above rest.\n",
    left.moved, left.startPwm, left.endPwm, right.moved, right.startPwm, right.endPwm, left.peakMA, right.peakMA);
  if(fabsf(left.moved) < ST_YAW_ANGLE * 0.5f || fabsf(right.moved) < ST_YAW_ANGLE * 0.5f) {
    float peak = left.peakMA > right.peakMA ? left.peakMA : right.peakMA;
    Console::console.printfBroadcast(peak > 300 ? "Warning: yaw motor draws current but the gyro sees no rotation (blocked, or the IMU doesn't turn with it?)\n"
                                                : "Warning: yaw motor: no rotation and hardly any current: not powered or not connected?\n");
  } else {
    Console::console.printfBroadcast("Yaw motor OK (positive PWM turns %s).\n", left.moved > 0 ? "left" : "right");
  }
  return result;
}

Result BB8::servoTest(ConsoleStream *stream) {
  // Check servos
  servosOK_ = false;
  if(bb::Servos::servos.isStarted() == false) {
    Console::console.printfBroadcast("Critical error: Servo subsystem not started!\n");
    return bb::RES_SUBSYS_HW_DEPENDENCY_MISSING;
  }

  bb::Servos::servos.switchTorque(Servos::ID_ALL, false);
  setServoParameters();
  bb::Servos::servos.switchTorque(Servos::ID_ALL, true);

  // Home all four slowly (each to the middle of its range, offset included) and report each, instead of stopping at
  // the first: a missing or stuck servo is named. Body roll first, with a higher load limit (it carries the dome
  // weight). Only the body roll servo is required; missing dome servos (dome off) are reported and skipped.
  static const float HOME_VEL = 2.0f;   // rev/min, about 12 deg/s
  struct { int id; const char* name; unsigned int maxLoad; } servos[] = {
    {BODY_ROLL_SERVO, "body roll", 95}, {DOME_PITCH_SERVO, "dome pitch", 50},
    {DOME_ROLL_SERVO, "dome roll", 50}, {DOME_HEADING_SERVO, "dome heading", 50} };
  bool allOK = true;
  for(auto& sv: servos) {
    if(!bb::Servos::servos.hasServoWithID(sv.id)) {
      Console::console.printfBroadcast("Servo %d (%s) not found%s\n", sv.id, sv.name, sv.id == BODY_ROLL_SERVO ? "!" : " (dome off?): skipped.");
      if(sv.id == BODY_ROLL_SERVO) allOK = false;
    } else if(bb::Servos::servos.home(sv.id, HOME_VEL, sv.maxLoad, stream) != RES_OK) {
      Console::console.printfBroadcast("Homing servo %d (%s) failed!\n", sv.id, sv.name);
      allOK = false;
    } else {
      Console::console.printfBroadcast("Servo %d (%s) homed.\n", sv.id, sv.name);
    }
    if(sv.id == BODY_ROLL_SERVO) { rollController_.setRollGoal(0.0f); rollController_.setGoal(0.0f); }
  }
  if(!allOK) return RES_SUBSYS_HW_DEPENDENCY_MISSING;

  servosOK_ = true;
  Console::console.printfBroadcast("Servos OK.\n");
  return RES_OK;
}


void BB8::printExtendedStatus(ConsoleStream *stream) {
  if (stream == NULL) return;

  stream->printf("%s (%s): ", name(), description());

  if (isStarted()) {
    stream->printf("started, ");
    switch (operationStatus()) {
      case RES_OK:
        stream->printf("operational");
        break;
      default:
        stream->printf("not operational: ");
        stream->printf(errorMessage(operationStatus()));
        break;
    }
  } else stream->printf("stopped");

  float p, r, h;
  if(imu_.available()) {
    imu_.getFilteredPRH(p, r, h);
    stream->printf(", IMU: P%.1f R%.1f H%.1f", p, r, h);
  } else {
    stream->printf(", IMU n/a");
  }

  if (BB8BattStatus::batt.available(BB8BattStatus::BATT_1)) {
    stream->printf(", batt1: %fV %fmA", BB8BattStatus::batt.voltage(BB8BattStatus::BATT_1), BB8BattStatus::batt.current(BB8BattStatus::BATT_1));
  } else {
    stream->printf(", batt1 n/a");
  }

  if (BB8BattStatus::batt.available(BB8BattStatus::BATT_2)) {
    stream->printf(", batt2: %fV %fmA", BB8BattStatus::batt.voltage(BB8BattStatus::BATT_2), BB8BattStatus::batt.current(BB8BattStatus::BATT_2));
  } else {
    stream->printf(", batt2 n/a");
  }

  stream->printf(", roll servo max load %f, temp %dC, current limit %.0fmA, built " __DATE__ " " __TIME__ "\n", maxRollLoad_, rollTemp_, rollCurApplied_);
}

void BB8::switchDrive(DriveMode mode) {
#if BB8_AUTOTUNE
  if(mode == DRIVE_OFF && autotuneActive_) stopAutotune("drive switched off", false);
#endif
  if(mode != DRIVE_OFF && estopLatched()) {
    LOG(LOG_ERROR, "E-stop latched, drive stays off\n");
    return;
  }

  driveController_.reset();
  driveController_.setGoal(0);

  balanceController_.reset();
  balanceController_.setControlOffset(0);
  balanceController_.setGoal(0);
  velGoal_ = velRamped_ = accelCmdFilt_ = speedErr_ = 0;

  autoPosController_.reset();
  autoPosController_.setPresentAsGoal();

  posController_.reset();
  posController_.setPresentAsGoal();
  posControllerZero_ = posController_.present();

  driveMode_ = mode;
  switch(driveMode_) {
    case DRIVE_OFF: 
      setLED(LED_DRIVE, OFF);
      LOG(LOG_INFO, "Switched drive mode to off.\n");
      break;
    
    case DRIVE_VEL: 
      setLED(LED_DRIVE, GREEN);
      LOG(LOG_INFO, "Switched drive mode to velocity.\n");
      break;

    case DRIVE_POS: 
      setLED(LED_DRIVE, YELLOW);
      LOG(LOG_INFO, "Switched drive mode to position.\n");
      break;

    case DRIVE_AUTO_POS:
    default: 
      setLED(LED_DRIVE, BLUE);
      LOG(LOG_INFO, "Switched drive mode to auto_position.\n");
      break;
  }
}


// The remotes' inputs, once per control cycle (the receiver updates them in protocol_.step())
void BB8::stepRemoteInput() {
#if BB8_AUTOTUNE
  if(autotuneActive_) {   // the autotune drives (velocity mode, its speed and roll goals); no auto position
    velGoal_ = constrain(autotuneCmd_.vel, -params_.driveSpeedMax, params_.driveSpeedMax);
    rollController_.setRollGoal(constrain(autotuneCmd_.rollGoal, -params_.rollAngleMax, params_.rollAngleMax));
    return;
  }
#endif
  if(!commOK_) {   // remote lost (commTimeoutCB switched the drive off): bring the body back upright
    rollController_.setRollGoal(0.0f);
    return;
  }

  if(driveMode_ != DRIVE_OFF) {
    float vel = remVel_;

    // In DRIVE_VEL, if no drive input for a while, switch to AUTO_POS if enabled
    // No drive input = stick within drive_deadband (exact zero rarely happens with a real stick)
    if(fabs(vel) <= params_.driveSpeedDeadband && params_.autoPosControl == true) {
      // Switch 500 ms after the last input, but only once the droid has (nearly) stopped: the goal is the
      // position at the switch, so switching while still rolling makes it overshoot and pull back (about
      // 220 mm from 0.86 m/s in the simulation). On a slope DRIVE_VEL never gets slow, hence the max wait.
      unsigned long msNoInput = WRAPPEDDIFF(millis(), msSinceDriveInput_, ULONG_MAX);
      bool slow = params_.autoPosMaxSpeed <= 0 || fabs(driveEncoder_.presentSpeed()) <= params_.autoPosMaxSpeed ||
                  msNoInput > 500 + (unsigned long)(params_.autoPosMaxWait * 1000);
      if(msNoInput > 500 && slow && driveMode_ == DRIVE_VEL) {
        switchDrive(DRIVE_AUTO_POS);
      }
    } else { // We have drive input - switch to velocity control mode
      if(driveMode_ == DRIVE_AUTO_POS) {
        switchDrive(DRIVE_VEL);
      }
      msSinceDriveInput_ = millis();
    }

    if(driveMode_ == DRIVE_VEL) {
      if(fabs(vel) <= params_.driveSpeedDeadband) vel = 0;
      else vel *= params_.driveSpeedMax;
      velGoal_ = vel; // ramped and applied below
    } else if(driveMode_ == DRIVE_POS) {
      float posDelta = remVel_ * 1000;
      posController_.setGoal(posControllerZero_ + posDelta);
    }
  }

  // In roll_direct mode the servo is commanded from stepRollMotor() using this goal.
  rollController_.setRollGoal(-remTurn_ * params_.rollAngleMax * rollSpeedScale());
}

// 1 up to roll_range_speed, then roll_range_speed / |measured speed|: scales the pendulum range and the stick's lean goal.
float BB8::rollCurLimit() {
  if(rollTemp_ < 0 || rollTemp_ <= params_.rollTempStart) return params_.bodyRollCurMax;
  float hot = std::min(params_.rollCurHot, params_.bodyRollCurMax);
  if(rollTemp_ >= params_.rollTempEnd || params_.rollTempEnd <= params_.rollTempStart) return hot;
  float f = (rollTemp_ - params_.rollTempStart) / (params_.rollTempEnd - params_.rollTempStart);
  return params_.bodyRollCurMax + f * (hot - params_.bodyRollCurMax);
}

// Once a second: read the roll servo's temperature and derate its current limit (one bus read, ~0.5 ms).
void BB8::stepRollTemperature() {
  if(millis() - rollTempMillis_ < 1000) return;
  rollTempMillis_ = millis();
  int t = bb::Servos::servos.readTemperature(BODY_ROLL_SERVO);
  if(t < 0) return;   // keep the last value; the servo subsystem reports bus trouble itself
  rollTemp_ = t;
  if(params_.bodyRollCurMax <= 0) return;
  float lim = rollCurLimit();
  if(fabsf(lim - rollCurApplied_) >= 20) {
    rollCurApplied_ = lim;
    bb::Servos::servos.setGoalCur(BODY_ROLL_SERVO, lim);
  }
  bool derated = lim < params_.bodyRollCurMax;
  if(derated != rollDerated_) {
    rollDerated_ = derated;
    Console::console.printfBroadcast(derated ? "Roll servo at %dC: current limit reduced to %.0fmA\n" : "Roll servo at %dC: full current limit %.0fmA\n", rollTemp_, rollCurApplied_);
  }
}

float BB8::rollSpeedScale() {
  if(params_.rollRangeSpeed <= 0) return 1.0f;
  float v = fabsf(driveEncoder_.presentSpeed());
  return v > params_.rollRangeSpeed ? params_.rollRangeSpeed / v : 1.0f;
}

// Drive button, on press: primary toggles the drive between off and velocity (or auto position, if
// auto_pos_control is on), secondary between off and position. Not in MODE_OFF.
void BB8::driveButtonCB(float val, bool primary) {
  bool& pressed = driveBtnPressed_[primary ? 0 : 1];
  if(!pressed && val > 0.5f) {
    pressed = true;
    if(mode_ == MODE_OFF) return;
    if(primary) {
      if(driveMode_ == DRIVE_OFF || driveMode_ == DRIVE_POS) switchDrive(params_.autoPosControl ? DRIVE_AUTO_POS : DRIVE_VEL);
      else switchDrive(DRIVE_OFF);
    } else {
      if(driveMode_ != DRIVE_POS) switchDrive(DRIVE_POS);
      else switchDrive(DRIVE_OFF);
    }
  } else if(pressed && val < 0.5f) {
    pressed = false;
  }
}

void BB8::commTimeoutCB(Protocol* proto, float seconds) {
  (void)proto;
  if(driveMode_ != DRIVE_OFF) {
    LOG(LOG_ERROR, "No control packet since %f seconds - switching drive system off\n", seconds);
    switchDrive(DRIVE_OFF);
  }
  commOK_ = false;
  setLED(LED_COMM, RED);
}

// E-stop: freeze. BB-8 stands without balancing (counterweight), but with the balance control running, a sagging dome
// would make it drive. So the drive goes off; the step functions brake the motor and leave the servos (still
// powered) where they are while the E-stop is latched. The drive stays off after the reset.
void BB8::estopCB() {
  LOG(LOG_ERROR, "E-stop - freezing. \"bb8 estop reset\" clears it\n");
  switchDrive(DRIVE_OFF);
}

bool BB8::estopLatched() {
  return receiver_ != nullptr && receiver_->estopLatched();
}

// After every control packet: the comm LED blinks while packets come in
void BB8::dataFinishedCB(const NodeAddr& addr, uint8_t seqnum) {
  (void)addr; (void)seqnum;
  commOK_ = true;
  if(commLEDOn_ == false) {
    setLED(LED_COMM, WHITE);
    commLEDOn_ = true;
    Runloop::runloop.scheduleTimedCallback(100, [=]{ setLED(LED_COMM, OFF); commLEDOn_ = false; });
  }
}

Result BB8::handleConsoleCommand(const std::vector<String> &words, ConsoleStream *stream) {
  if (words.size() == 0) return RES_CMD_UNKNOWN_COMMAND;

  if(words[0] == "estop") {
    if(receiver_ == nullptr) return RES_SUBSYS_RESOURCE_NOT_AVAILABLE;
    if(words.size() > 2) return RES_CMD_INVALID_ARGUMENT_COUNT;
    if(words.size() == 2) {
      if(words[1] != "reset") return RES_CMD_INVALID_ARGUMENT;
      receiver_->resetEstop(); // the sticks must be centred once before they drive again
    }
    stream->printf("E-stop %s\n", receiver_->estopLatched() ? "latched" : "not latched");
    return RES_OK;
  }

  // these two move the motor and the servos
  if((words[0] == "selftest" || words[0] == "drive" || words[0] == "autotune") && estopLatched()) return RES_CMD_FAILURE;

#if BB8_AUTOTUNE
  if(words[0] == "autotune") {
    if(words.size() < 2 || words.size() > 3) return RES_CMD_INVALID_ARGUMENT_COUNT;
    if(words[1] == "stop") { stopAutotune("stopped"); return RES_OK; }
    if(words[1] == "status") {
      BB8Autotune::Params a = autotuneActive_ ? autotune_.params() : autotuneParamsNow();
      stream->printf("Autotune %s. drive kp %.3f ki %.3f | balance kp %.1f kd %.2f | accel %.0f decel %.0f | roll kp %.2f ki %.2f kd %.2f\n",
                     autotuneActive_ ? "running" : "not running", a.driveKp, a.driveKi, a.balKp, a.balKd, a.accel, a.decel,
                     a.rollKp, a.rollKi, a.rollKd);
      return RES_OK;
    }
    BB8Autotune::Phase ph;
    float share = 0.8f;
    if(words[1] == "drive") ph = BB8Autotune::DRIVE_LOOP;
    else if(words[1] == "balance") ph = BB8Autotune::BALANCE;
    else if(words[1] == "roll") ph = BB8Autotune::ROLL;
    else return RES_CMD_INVALID_ARGUMENT;
    if(words.size() == 3) {
      if(ph != BB8Autotune::BALANCE) return RES_CMD_INVALID_ARGUMENT_COUNT;
      share = words[2].toFloat();
      if(share < 0.5f || share > 0.98f) return RES_CMD_INVALID_ARGUMENT;
    }
    return startAutotune(ph, share, stream);
  }
#endif

  if(words[0] == "ramp") {   // bb8 ramp drive|yaw <max>: PWM 0 -> max -> 0, no voltage check (bench test)
    if(words.size() != 3) return RES_CMD_INVALID_ARGUMENT_COUNT;
    bool yaw = words[1] == "yaw";
    if(!yaw && words[1] != "drive") return RES_CMD_INVALID_ARGUMENT;
    int maxPwm = words[2].toInt();
    if(maxPwm < 1 || maxPwm > 255) return RES_CMD_INVALID_ARGUMENT;
    rampTest(yaw, maxPwm, stream);
    return RES_OK;
  }

  if(words[0] == "selftest") {
    if(words.size() != 1) return RES_CMD_INVALID_ARGUMENT_COUNT;
    Result res = selfTest(stream);
    stream->printf("%s\n", errorMessage(res));
    return RES_OK;
  }

  else if (words[0] == "running_status") {
    if (words.size() != 2) return RES_CMD_INVALID_ARGUMENT_COUNT;
    if (words[1] == "on" || words[1] == "true") {
      runningStatus_ = true;
      return RES_OK;
    } else if (words[1] == "off" || words[1] == "false") {
      runningStatus_ = false;
      return RES_OK;
    }
    return RES_CMD_INVALID_ARGUMENT;
  }

  else if (words[0] == "play_sound") {
    if (words.size() != 3) return RES_CMD_INVALID_ARGUMENT_COUNT;
    int folder = words[1].toInt();
    int sound = words[2].toInt();
    if (BB8Sound::sound.playFolder(folder, sound) == false) return RES_CMD_FAILURE;
    return RES_OK;
  }

  else if (words[0] == "calibrate") {
    imu_.calibrate(stream);
  }

  else if (words[0] == "drive") {
    if (words.size() != 3) return RES_CMD_INVALID_ARGUMENT_COUNT;

    if (words[1] == "pwm") {
      pwmControl_ = true;
      driveMotor_.set(words[2].toFloat());
      driveMotor_.setEnabled(true);
      return RES_OK;
    } else if (words[1] == "position") {
      pwmControl_ = false;
      driveEncoder_.setMode(bb::Encoder::INPUT_POSITION);
      driveController_.setGoal(words[2].toFloat());
      driveMotor_.setEnabled(true);
      return RES_OK;
    } else if (words[1] == "speed") {
      pwmControl_ = false;
      driveEncoder_.setMode(bb::Encoder::INPUT_SPEED);
      driveController_.setGoal(words[2].toFloat());
      return RES_OK;
    } else return RES_CMD_INVALID_ARGUMENT;
  }

  else if (words[0] == "mode") {
    if (words.size() == 1) {
      switch (mode_) {
        case MODE_OFF:
          if (stream) stream->printf("off\n");
          break;
        case MODE_ROLL_CONTROL_ONLY:
          if (stream) stream->printf("roll\n");
          break;
        case MODE_SPEED_CONTROL_ONLY:
          if (stream) stream->printf("speed\n");
          break;
        case MODE_SPEED_ROLL_CONTROL:
          if (stream) stream->printf("speed_roll\n");
          break;
        case MODE_POS_CONTROL:
          if (stream) stream->printf("pos\n");
          break;
        case MODE_KIOSK:
          if (stream) stream->printf("kiosk\n");
          break;
        case MODE_CALIB:
          if (stream) stream->printf("calib\n");
          break;
        default:
          if (stream) stream->printf("unknown\n");
          break;
      }
      return RES_OK;
    } else if (words.size() == 2) {
      if (words[1] == "off") return setMode(MODE_OFF);
      else if (words[1] == "roll") return setMode(MODE_ROLL_CONTROL_ONLY);
      else if (words[1] == "speed") return setMode(MODE_SPEED_CONTROL_ONLY);
      else if (words[1] == "speed_roll") return setMode(MODE_SPEED_ROLL_CONTROL);
      else if (words[1] == "pos") return setMode(MODE_POS_CONTROL);
      else if (words[1] == "kiosk") return setMode(MODE_KIOSK);
      else if (words[1] == "calib") return setMode(MODE_CALIB);
      else return RES_CMD_INVALID_ARGUMENT;
    } else
      return RES_CMD_INVALID_ARGUMENT_COUNT;
  }

  else if (words[0] == "set_pixel") {
    if (words.size() != 5) return RES_CMD_INVALID_ARGUMENT_COUNT;
    uint8_t p, r, g, b;
    p = words[1].toInt();
    r = words[2].toInt();
    g = words[3].toInt();
    b = words[4].toInt();

    setLED(WhichLED(p), r, g, b);

    return RES_OK;
  }

  return bb::Subsystem::handleConsoleCommand(words, stream);
}

void BB8::printCurrentSystemStatus(ConsoleStream *stream) {
  float r, p, h;
  imu_.getFilteredPRH(p, r, h);
  String str = commOK_ ? "Remote: " : "No remote. Last: ";
  str += String("turn ") + remTurn_ + " vel " + remVel_ + " head P" + remP_ + " R" + remR_ + " H" + remH_ +
         (remHeadCtl_ > 0.5f ? " (held) " : " ");

  str += String("Gyro: R") + r + " P" + p + " H" + h;

  if (stream != NULL) stream->printf("%s\n", str.c_str());
  else Console::console.printfBroadcast("%s\n", str.c_str());
}

Result BB8::setLED(WhichLED which, uint8_t r, uint8_t g, uint8_t b) {
  statusPixels_.setPixelColor(int(which), r, g, b);
  statusPixels_.show();
  return RES_OK;
}

Result BB8::setLED(WhichLED which, WhatColor color) {
  switch(color) {
    case RED: return setLED(which, 255, 0, 0); break;
    case GREEN: return setLED(which, 0, 255, 0); break;
    case BLUE: return setLED(which, 0, 0, 255); break;
    case YELLOW: return setLED(which, 255, 255, 0); break;
    case WHITE: return setLED(which, 255, 255, 255); break;
    case OFF: default: return setLED(which, 0, 0, 0); break;
  }
  return RES_COMMON_NOT_IN_LIST;
}

void BB8::setLEDBrightness(uint8_t brightness) {
  statusPixels_.setBrightness(brightness);
  statusPixels_.show();
}
// The parameters, in BBRemotes' registry: groups, names, ranges and steps as in the BB-8 simulation (BBDroids
// Simulator, plugins/bb8/BB8Plugin.cpp), so its parameter list and the droid's are the same. Names have at most
// 17 characters; where the old firmware name was longer, it's in the help text.
#if BB8_AUTOTUNE
// ---- Autotune

void bb8AutotuneLog(const char* line) { Console::console.printfBroadcast("Autotune: %s\n", line); }

BB8Autotune::Params BB8::autotuneParamsNow() const {
  return BB8Autotune::Params{params_.driveSpeedKp, params_.driveSpeedKi, params_.balKp, params_.balKd, params_.driveAccelMax,
                             params_.driveDecelMax, params_.rollKp, params_.rollKi, params_.rollKd,
                             0, 0, 0};   // no lean feedforward / S-curve in the firmware yet (BALANCE_FF: simulator only)
}

Result BB8::startAutotune(BB8Autotune::Phase phase, float speedShare, ConsoleStream* stream) {
  if(autotuneActive_) { stream->printf("Autotune already running (bb8 autotune stop)\n"); return RES_CMD_FAILURE; }
  if(estopLatched() || !imu_.available()) { stream->printf("E-stop latched or no IMU\n"); return RES_CMD_FAILURE; }
  if(mode_ == MODE_OFF) { stream->printf("Mode is off (servos without torque)\n"); return RES_CMD_FAILURE; }
  if(phase == BB8Autotune::BALANCE_FF) { stream->printf("Balance with feedforward: not in the firmware yet\n"); return RES_CMD_FAILURE; }
  if(params_.rollDirect || !servosOK_) {
    if(phase == BB8Autotune::ROLL) { stream->printf("Roll: needs the servos and the roll controller (roll_direct off)\n"); return RES_CMD_FAILURE; }
  }
  autotuneSavedMode_ = driveMode_;
  // Velocity mode for the whole run: the autotune commands speeds, and auto position between its trials would move
  // the droid
  switchDrive(DRIVE_VEL);
  if(driveMode_ != DRIVE_VEL) return RES_CMD_FAILURE;
  autotune_.limits.follow = speedShare;
  autotune_.start(phase, autotuneParamsNow());
  autotuneCmd_ = BB8Autotune::Command{0, 0};
  autotuneDiv_ = 0;
  autotuneActive_ = true;
  return RES_OK;
}

void BB8::stopAutotune(const char* why, bool restoreMode) {
  if(!autotuneActive_) return;
  autotuneActive_ = false;      // first: switchDrive() below must not come back here
  if(autotune_.phase() != BB8Autotune::DONE && autotune_.phase() != BB8Autotune::ABORTED) {
    Console::console.printfBroadcast("Autotune stopped: %s\n", why);
    autotune_.stop();
  }
  velGoal_ = 0;
  rollController_.setRollGoal(0);
  if(restoreMode && !estopLatched()) switchDrive(autotuneSavedMode_);
}

void BB8::applyAutotuneParams(const BB8Autotune::Params& a) {
  params_.driveSpeedKp = a.driveKp; params_.driveSpeedKi = a.driveKi; params_.balKp = a.balKp; params_.balKd = a.balKd;
  params_.driveAccelMax = a.accel; params_.driveDecelMax = a.decel;
  params_.rollKp = a.rollKp; params_.rollKi = a.rollKi; params_.rollKd = a.rollKd;
  // the gains only: setControlParameters() would reset the controllers in the middle of a trial
  driveController_.setControlParameters(params_.driveSpeedKp, params_.driveSpeedKi, params_.driveSpeedKd);
  if(params_.driveSpeedKi > 0) {
    float errIMax = params_.driveSpeedIMax / (params_.driveSpeedKi * driveEncoder_.controlGain());
    driveController_.setIBounds(-errIMax, errIMax);
  } else {
    driveController_.setIBounds(0, 0);
  }
  balanceController_.setControlParameters(params_.balKp, params_.balKi, params_.balKd);
  rollController_.setRollParameters(params_.rollKp, params_.rollKi, params_.rollKd, params_.rollKff);
}

// Called from stepDriveMotor() (100 Hz); the autotune runs at 50 Hz. Its command goes into the setpoints in
// stepRemoteInput().
void BB8::stepAutotune() {
  if(++autotuneDiv_ < 2) return;
  autotuneDiv_ = 0;
  float p, r, h;
  imu_.getFilteredPRH(p, r, h);   // r: the roll controller's input (IMU_ROLL), so a roll goal is in the same axis
  // The roll servo's present current / load, raw: 0.1 % units on load-type X servos, ~2.7 mA on XM/XH (stall ~850
  // at 12 V), so /1000 is about the share of stall torque in both
  float load = servosOK_ ? fabsf(Servos::servos.load(BODY_ROLL_SERVO)) / 1000.0f : 0;
  float dp, dr, dh;
  imu_.getGyroMeasurement(dp, dr, dh);   // sign of d(pitch)/dt: check on BB-8 (only BALANCE_FF uses it)
  BB8Autotune::Sensors s{millis() / 1000.0f, driveEncoder_.presentSpeed(), driveEncoder_.presentPosition(), p, r,
                         driveMotor_.present(), velRamped_, load, accelCmdFilt_ * 1000, dp, domePitchAngle()};
  autotuneCmd_ = autotune_.step(s);
  if(autotune_.paramsChanged()) applyAutotuneParams(autotune_.params());
  if(autotune_.phase() == BB8Autotune::DONE || autotune_.phase() == BB8Autotune::ABORTED) {
    const BB8Autotune::Params& a = autotune_.params();
    Console::console.printfBroadcast("Autotune %s: drive kp %.3f ki %.3f | balance kp %.1f kd %.2f | roll kp %.2f ki %.2f kd %.2f "
                                     "(in use now, not stored: \"store\" keeps them)\n",
                                     autotune_.phase() == BB8Autotune::DONE ? "done" : "aborted",
                                     a.driveKp, a.driveKi, a.balKp, a.balKd, a.rollKp, a.rollKi, a.rollKd);
    stopAutotune("finished");
  }
}
#endif // BB8_AUTOTUNE

void BB8::registerParameters() {
  using bb::rmt::ParameterGroup;
  using bb::rmt::ParameterRegistry;
  BB8Params& p = params_;

  ParameterGroup& drive = ParameterRegistry::global().group("drive");
  drive.add("drive_speed_max", p.driveSpeedMax).range(100, 3000).step(50).help("Max speed for drive controller, mm/s");
  drive.add("drive_deadband", p.driveSpeedDeadband).range(0, 0.2).step(0.005).help("Deadband for drive speed controller (was drive_speed_deadband)");
  drive.add("drive_accel_max", p.driveAccelMax).range(0, 6000).step(50).help("Ramp on the remote speed setpoint in mm/s^2 (0 = off)");
  drive.add("drive_decel_max", p.driveDecelMax).range(0, 8000).step(50).help("Ramp while braking in mm/s^2 (0 = same as drive_accel_max)");
  drive.add("drive_speed_kp", p.driveSpeedKp).range(0, 0.5).step(0.005).help("Proportional constant for drive speed controller");
  drive.add("drive_speed_ki", p.driveSpeedKi).range(0, 2).step(0.01).help("Integral constant for drive speed controller");
  drive.add("drive_speed_kd", p.driveSpeedKd).range(0, 0.1).step(0.001).help("Derivative constant for drive speed controller");
  drive.add("drive_speed_imax", p.driveSpeedIMax).range(0, 255).step(1).help("Max I share of the drive speed controller in PWM (bounds ki*errI)");
  drive.add("bal_kp", p.balKp).range(0, 80).step(0.5).help("Proportional constant for drive balance controller");
  drive.add("bal_ki", p.balKi).range(0, 30).step(0.5).help("Integral constant for drive balance controller");
  drive.add("bal_kd", p.balKd).range(0, 5).step(0.05).help("Derivative constant for drive balance controller");
  drive.add("auto_pos_control", p.autoPosControl).help("Automatically switch to position control");
  drive.add("auto_pos_kp", p.autoPosKp).range(0, 20).step(0.1).help("Proportional constant for auto position PID controller");
  drive.add("auto_pos_ki", p.autoPosKi).range(0, 5).step(0.05).help("Integrative constant for auto position PID controller");
  drive.add("auto_pos_kd", p.autoPosKd).range(0, 2).step(0.01).help("Derivative constant for auto position PID controller");
  drive.add("auto_pos_maxspeed", p.autoPosMaxSpeed).range(0, 500).step(5).help("Auto position: switch only below this measured speed in mm/s (0 = no condition) (was auto_pos_max_speed)");
  drive.add("auto_pos_max_wait", p.autoPosMaxWait).range(0, 5).step(0.1).help("Auto position: switch at the latest this many seconds after the 500 ms delay");
  drive.add("pos_kp", p.posKp).range(0, 10).step(0.05).help("Proportional constant for position PID controller");
  drive.add("pos_ki", p.posKi).range(0, 5).step(0.05).help("Integrative constant for position PID controller");
  drive.add("pos_kd", p.posKd).range(0, 2).step(0.01).help("Derivative constant for position PID controller");

  ParameterGroup& roll = ParameterRegistry::global().group("roll");
  roll.add("roll_kp", p.rollKp).range(0, 3).step(0.05).help("Roll controller P gain (deg body tilt per deg roll error)");
  roll.add("roll_ki", p.rollKi).range(0, 3).step(0.05).help("Roll controller I gain (deg body tilt per deg*s roll error)");
  roll.add("roll_kd", p.rollKd).range(0, 2).step(0.01).help("Roll controller damping on gyro roll rate (deg body tilt per deg/s)");
  roll.add("roll_kff", p.rollKff).range(0, 1.5).step(0.05).help("Roll controller feedforward from roll goal (1.0 = like roll_direct)");
  roll.add("roll_kd_speed", p.rollKdSpeed).range(0, 3000).step(50).help("Roll: above this speed (mm/s), roll_kd is scaled by roll_kd_speed/|speed| (0 = off)");
  roll.add("roll_imax", p.rollIMax).range(0, 200).step(1).help("Max integral error for roll controller");
  roll.add("roll_ibleed_tau", p.rollIBleedTau).range(0, 3).step(0.05).help("Roll: time constant for bleeding the I state when returning towards zero (0 = off)");
  roll.add("roll_return_win", p.rollReturnWindow).range(0, 5).step(0.1).help("Roll: seconds after a stick move towards center during which the I bleed is active (was roll_return_window)");
  roll.add("roll_shaper", p.rollShaper).range(0, 2).help("Roll goal input shaper: 0 = off, 1 = ZV, 2 = ZVD");
  roll.add("roll_shaper_t", p.rollShaperT).range(0, 4).step(0.05).help("Roll goal input shaper period in seconds (max 4)");
  roll.add("roll_angle_max", p.rollAngleMax).range(0, 30).step(0.5).help("Maximum roll angle settable by remote");
  roll.add("roll_direct", p.rollDirect).help("Direct roll servo control instead of the roll controller");
  roll.add("roll_inhibit", p.rollInhibit).help("Inhibit roll controller output (but continue updating). Default true while testing");
  roll.add("roll_debug", p.rollDebug).help("Debug output from the roll controller");
  roll.add("roll_torque_pct", p.rollTorquePercent).range(0, 100).step(1).help("Abort roll motion if this percentage of torque is exceeded (was roll_torque_percent)");
  roll.add("body_roll_range", p.bodyRollRange).range(0, 40).step(0.5).help("Body roll plus-minus range, pendulum degrees (servo degrees = range x body_roll_ratio)");
  roll.add("body_roll_cur_max", p.bodyRollCurMax).range(0, 2300).step(50).help("Roll servo current limit in mA (current-limited position mode, overload shutdown off); 0 = plain position mode");
  roll.add("body_roll_srv_kp", p.bodyRollSrvKp).range(0, 16000).step(100).help("Roll servo's own position P gain (servo units, default 800): stiffness in current-limited mode");
  roll.add("body_roll_srv_ki", p.bodyRollSrvKi).range(0, 16000).step(10).help("Roll servo's own position I gain (servo units, default 0)");
  roll.add("roll_temp_start", p.rollTempStart).range(20, 80).step(1).help("Roll servo temperature (C) above which body_roll_cur_max is reduced");
  roll.add("roll_temp_end", p.rollTempEnd).range(20, 80).step(1).help("Roll servo temperature (C) at which the limit is down to roll_cur_hot (servo shuts down at 80)");
  roll.add("roll_cur_hot", p.rollCurHot).range(0, 2300).step(50).help("Roll servo current limit (mA) at roll_temp_end and above");
  roll.add("roll_range_speed", p.rollRangeSpeed).range(0, 3000).step(50).help("Above this speed (mm/s) the roll range and lean goal shrink by roll_range_speed/|speed| (0 = off)");
  roll.add("body_roll_ratio", p.bodyRollReduction).range(0.5, 4).step(0.05).help("Servo degrees per degree of pendulum tilt (linkage ratio)");
  roll.add("body_roll_offset", p.bodyRollOffset).range(-20, 20).step(0.5).help("Body roll servo offset, degrees");
  roll.add("body_roll_vel", p.bodyRollVel).range(0, 1000).step(10).help("Velocity for roll servo (Dynamixel units)");
  roll.add("body_roll_accel", p.bodyRollAccel).range(0, 200).step(1).help("Acceleration for roll servo (Dynamixel units)");
  roll.add("body_roll_rev", p.bodyRollServoReverse).help("Reverse the body roll servo (was body_roll_servo_reverse)");

  ParameterGroup& dome = ParameterRegistry::global().group("dome");
  dome.add("dome_pitch_range", p.domePitchRange).range(0, 90).step(1).help("Dome pitch plus-minus range at the dome (after the 2:1 Bowden), degrees");
  dome.add("dome_pitch_offset", p.domePitchOffset).range(-20, 20).step(0.5).help("Dome pitch servo offset, degrees");
  dome.add("dome_pitch_vel", p.domePitchVel).range(0, 1000).step(10).help("Velocity for dome pitch servo (Dynamixel units)");
  dome.add("dome_pitch_rev", p.domePitchServoReverse).help("Reverse the dome pitch servo (was dome_pitch_servo_reverse)");
  dome.add("dome_roll_range", p.domeRollRange).range(0, 45).step(1).help("Dome roll plus-minus range at the dome (after the 2:1 Bowden), degrees");
  dome.add("dome_roll_offset", p.domeRollOffset).range(-20, 20).step(0.5).help("Dome roll servo offset, degrees");
  dome.add("dome_roll_vel", p.domeRollVel).range(0, 1000).step(10).help("Velocity for dome roll servo (Dynamixel units)");
  dome.add("dome_roll_rev", p.domeRollServoReverse).help("Reverse the dome roll servo (was dome_roll_servo_reverse)");
  dome.add("dome_hdg_range", p.domeHeadingRange).range(0, 180).step(1).help("Dome heading servo plus-minus range, degrees (was dome_heading_range)");
  dome.add("dome_hdg_offset", p.domeHeadingOffset).range(-45, 45).step(0.5).help("Dome heading servo offset, degrees (was dome_heading_offset)");
  dome.add("dome_hdg_vel", p.domeHeadingVel).range(0, 1000).step(10).help("Velocity for dome heading servo (was dome_heading_vel)");
  dome.add("dome_hdg_rev", p.domeHeadingServoReverse).help("Reverse the dome heading servo (was dome_heading_servo_reverse)");
  dome.add("dome_remote_rate", p.domeRemoteRate).range(0, 300).step(5).help("Slew limit on the remote dome pitch/roll command in deg/s around the sphere center (0 = off)");
  dome.add("dome_accel_tau", p.domeAccelTau).range(0, 3).step(0.05).help("Low-pass time constant (s) on commanded acceleration for fa_accel_to_dome");
  dome.add("dome_comp_remote", p.domeCompRemoteOnly).help("fa_dome_pitch_wt acts only on the remote share of dome pitch (was dome_comp_remote_only)");

  ParameterGroup& fa = ParameterRegistry::global().group("fa");
  fa.add("fa_speed_to_dome", p.faSpeedSPToDome).range(-0.05, 0.05).step(0.001).help("Dome pitch (servo deg) per mm/s of speed setpoint (was fa_speed_sp_to_dome)");
  fa.add("fa_roll_to_dome", p.faRollSPToDome).range(-2, 2).step(0.05).help("Dome roll per deg of roll setpoint (was fa_roll_sp_to_dome)");
  fa.add("fa_dome_pitch_wt", p.faDomePitchToWeight).range(-2, 2).step(0.01).help("Balance setpoint shift (deg pendulum) per deg of measured dome pitch around sphere center (0 = off) (was fa_dome_pitch_to_weight)");
  fa.add("fa_dome_roll_wt", p.faDomeRollToWeight).range(-2, 2).step(0.01).help("Counterweight tilt per degree of measured dome roll, both around sphere center (0 = off) (was fa_dome_roll_to_weight)");
  fa.add("fa_accel_to_dome", p.faAccelToDome).range(-40, 40).step(0.5).help("Dome pitch (deg around sphere center) per m/s^2 commanded acceleration (0 = off)");
  fa.add("fa_dome_sp_accel", p.faDomeSPAccel).range(-0.1, 0.1).step(0.001).help("Dome pitch (servo deg) per mm/s of speed error, setpoint minus measured (0 = off)");
}
