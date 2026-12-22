#include "DODroid.h"
#include "DOConfig.h"
#include "DOBattStatus.h"
#include "DOSound.h"
#include "BuilderID.h"
#include <SAMD_PWM.h>
#include <map>
#include "../resources/systemsounds.h"

#include "DOHeadInterface.h"

static const char* REMOTE_STATE_KEY = "bbr.state";   // BBRemotes' stored state in bb::FlashStore

#include <MCS/BBRMPacket.h>

#define SD_CARD_CHECK 0    // periodic SD card check in step(), see there

DODroid DODroid::droid;
DOParams DODroid::params_;
static head::Parameters headParameters_;
static int eyesOffset_ = 0;

static float minPwmFreq = 200.0f;
static float maxPwmFreq = 500.0f;
static float detune = 0.0f;
static std::map<uint8_t, SAMD_PWM*> pwms;

static void configureTimers() {
  pwms[P_LEFT_PWMA] = new SAMD_PWM(P_LEFT_PWMA, minPwmFreq, 0);
  pwms[P_LEFT_PWMB] = new SAMD_PWM(P_LEFT_PWMB, minPwmFreq, 0);;
  pwms[P_RIGHT_PWMA] = new SAMD_PWM(P_RIGHT_PWMA, minPwmFreq, 0);
  pwms[P_RIGHT_PWMB] = new SAMD_PWM(P_RIGHT_PWMB, minPwmFreq, 0);
  pwms[P_LEFT_PWMA]->setPWM();
  pwms[P_LEFT_PWMB]->setPWM();
  pwms[P_RIGHT_PWMA]->setPWM();
  pwms[P_RIGHT_PWMB]->setPWM();
}

static void customAnalogWrite(uint8_t pin, uint8_t dutycycle) {
  SAMD_PWM* pwm = pwms[pin];
  if(pwm == nullptr) {
    return;
  }
  float f = map(dutycycle, 0, 255, minPwmFreq, maxPwmFreq);
  if(pin == P_RIGHT_PWMA || pin == P_RIGHT_PWMB) f += detune/2;
  else f -= detune/2;
  pwm->setPWM(pin, f, map(dutycycle, 0, 255, 0.0, 100.0));
}

DODroid::DODroid():
  imu_(),

  leftMotor_(P_LEFT_PWMA, P_LEFT_PWMB), 
  rightMotor_(P_RIGHT_PWMA, P_RIGHT_PWMB), 
  leftEncoder_(P_LEFT_ENCA, P_LEFT_ENCB, bb::Encoder::INPUT_SPEED, bb::Encoder::UNIT_MILLIMETERS),
  rightEncoder_(P_RIGHT_ENCA, P_RIGHT_ENCB, bb::Encoder::INPUT_SPEED, bb::Encoder::UNIT_MILLIMETERS),

  lSpeedController_(leftEncoder_, leftMotor_),
  rSpeedController_(rightEncoder_, rightMotor_),

  balanceInput_(imu_, bb::IMUControlInput::IMU_PITCH),

  velOutput_(lSpeedController_, rSpeedController_),

  balanceController_(balanceInput_, velOutput_),

  posInput_(leftEncoder_, rightEncoder_),
  posOutput_(velOutput_),
  autoPosController_(posInput_, posOutput_),
  posController_(posInput_, posOutput_),

  statusPixels_(3, P_STATUS_NEOPIXEL, NEO_GRB+NEO_KHZ800),

  receiver_(nullptr)
{
  // Pull down the GND pins for the motor controllers.
  pinMode(PULL_DOWN_15, OUTPUT);
  digitalWrite(PULL_DOWN_15, LOW);
  pinMode(PULL_DOWN_20, OUTPUT);
  digitalWrite(PULL_DOWN_20, LOW);

  statusPixels_.begin();
  statusPixels_.setBrightness(2);
  statusPixels_.show();

  name_ = "d-o";

  description_ = "D-O Main System";
  help_ = "Available commands:\n"\
"\tstatus\t\tPrint Status\n"\
"\tselftest\tRun self test\n"\
"\tdrive {off|pos|vel}\tSwitch drive system to off, position control, or velocity control\n"\
"\tplay_sound [<folder>] <num>\tPlay sound\n"\
"\testop [reset]\tShow whether the E-stop is latched, or clear it\n"\
"\tset_aerials A1 [A2 A3]\tMove aerials. A1, A2, A3: Angle between 0 and 180\n"\
"Parameters and the crash report are top-level commands: params, param, store, crash\n";
  started_ = false;

  operationStatus_ = RES_SUBSYS_NOT_STARTED;
  setLED(LED_STATUS, WHITE);
  setLED(LED_COMM, OFF);
  setLED(LED_DRIVE, OFF);

  commLEDOn_ = false;
  msLastLeftCtrlPacket_ = msLastRightCtrlPacket_ = msLastPrimaryCtrlPacket_ = 0;
}

Result DODroid::initialize(Uart* remoteUart) {
  registerParameters();

  configureTimers();
  leftMotor_.setCustomAnalogWrite(&customAnalogWrite);
  rightMotor_.setCustomAnalogWrite(&customAnalogWrite);

  // Parameters: served to Monaco Deck and the remotes by BBRemotes, saved on their "save" (or the console's
  // store) to flash. Loaded before the controllers are set up from them (start(), setControlParameters()).
  // Both live in LibBB's FlashStore (one 2 KB RAM image, BB_STORAGE_SIZE in platformio.ini): the parameter
  // groups under the registry's keys, BBRemotes' stored state (pairing, mixes, channel) as REMOTE_STATE_KEY.
  bb::FlashStore::store.begin();
  bb::rmt::ParameterRegistry& registry = bb::rmt::ParameterRegistry::global();
  registry.setStorageFunctions(
    [](const std::string& key, void* data, size_t maxSize) { return bb::FlashStore::store.read(key.c_str(), data, maxSize); },
    [](const std::string& key, const void* data, size_t size) { return bb::FlashStore::store.write(key.c_str(), data, size); });
  registry.load();
  registry.setChangeCallback([this](bb::rmt::ParameterGroup&, bb::rmt::Parameter&, bb::rmt::Parameter::Source) {
    applyParameters();
  });

  lSpeedController_.setAutoUpdate(false);
  rSpeedController_.setAutoUpdate(false);

  balanceController_.setAutoUpdate(false);
  balanceController_.setReverse(true); // FIXME Not quite sure anymore why we're reversing here, we should be forwarding. Check!
  //balanceController_.setDebug(true);
 
  imu_.setRotationAroundZ(bb::IMU::ROTATE_90);

  //setPacketSource(PACKET_SOURCE_DROID);

  protocol_.init("DODroid", DEFAULT_RCHAN, DEFAULT_RPAN, remoteUart);
  protocol_.setBuilderId(BUILDER_ID);
  protocol_.setStationId(0);
  protocol_.setDroidType(bb::rmt::DROID_TYPE_BALANCING_1AXIS); // goes out in discovery (station detail) and with the model query
  protocol_.setModelName("DO");                       // the Transmitter loads DO/model.urdf
  //protocol_.init(remoteUart);
  receiver_ = protocol_.createReceiver();
  if(receiver_ == nullptr) {
    bb::printf("Could not create receiver\n");
    return RES_SUBSYS_HW_DEPENDENCY_MISSING;
  }

  registerTelemetryChannels();

  uint8_t turnInput = receiver_->addInput("turn", remTurn_);
  uint8_t velInput = receiver_->addInput("vel", remVel_);
  uint8_t headPInput = receiver_->addInput("headP", remP_);
  uint8_t headRInput = receiver_->addInput("headR", remR_);
  uint8_t headHInput = receiver_->addInput("headH", remH_);
  uint8_t nodInput = receiver_->addInput("nod", remLean_);
  uint8_t volInput = receiver_->addInput("vol", remVol_);
  uint8_t primDMI = receiver_->addInput("drvVel", [this](float v){primaryDriveButtonCB(v);});
  uint8_t secDMI = receiver_->addInput("drvPos", [this](float v){secondaryDriveButtonCB(v);});
  uint8_t play1Input = receiver_->addInput("playGreet", [this](float v){playSoundCB(v, 2);});
  uint8_t play2Input = receiver_->addInput("playHappy", [this](float v){playSoundCB(v, 3);});
  uint8_t play3Input = receiver_->addInput("playSad", [this](float v){playSoundCB(v, 4);});
  uint8_t twitch1Input = receiver_->addInput("twitch1", remAerial1_);
  uint8_t twitch2Input = receiver_->addInput("twitch2", remAerial2_);
  uint8_t twitch3Input = receiver_->addInput("twitch3", remAerial3_);

  protocol_.setCommTimeoutWatchdog(0.5, [this](Protocol* p, float s) {commTimeoutCB(p, s);});

  receiver_->setMix(turnInput, AxisMix(0, INTERP_LIN_CENTERED));
  receiver_->setMix(velInput, AxisMix(1, INTERP_LIN_CENTERED));
  receiver_->setMix(headPInput, AxisMix(bb::rmt::AXIS_ROT_P, INTERP_LIN_CENTERED));
  receiver_->setMix(headRInput, AxisMix(bb::rmt::AXIS_ROT_R, INTERP_LIN_CENTERED));
  receiver_->setMix(headHInput, AxisMix(4, INTERP_LIN_CENTERED));
  receiver_->setMix(volInput, AxisMix(8, INTERP_LIN_POSITIVE));
  receiver_->setMix(play1Input, AxisMix(11, INTERP_LIN_POSITIVE));
  receiver_->setMix(play2Input, AxisMix(12, INTERP_LIN_POSITIVE));
  receiver_->setMix(play3Input, AxisMix(14, INTERP_LIN_POSITIVE));
  receiver_->setMix(primDMI, AxisMix(15, INTERP_LIN_POSITIVE));
  
  receiver_->setMix(nodInput, AxisMix(1+SECONDARY_ADD, INTERP_LIN_CENTERED));
  receiver_->setMix(secDMI, AxisMix(15+SECONDARY_ADD, INTERP_LIN_POSITIVE));
  receiver_->setMix(twitch1Input, AxisMix(16+SECONDARY_ADD, INTERP_LIN_POSITIVE));
  receiver_->setMix(twitch2Input, AxisMix(17+SECONDARY_ADD, INTERP_LIN_POSITIVE));
  receiver_->setMix(twitch3Input, AxisMix(18+SECONDARY_ADD, INTERP_LIN_POSITIVE));

  // The head follows the remote's rotation only while this is held. Put it on any button of a remote (Actions... >
  // On buttons...). It ends by itself on a lost link and an E-stop.
  receiver_->actions().group("Head").addHold("Move", [this](bool on) { headMove_.hold(on); });

  // After an E-stop or a lost link the stick must be centred once. The library only does this by itself for the
  // standard input names ("Speed", "TurnRate").
  receiver_->setRequiresNeutralToArm(turnInput, true);
  receiver_->setRequiresNeutralToArm(velInput, true);
  receiver_->setEstopCallback([this]() { estopCB(); });
  receiver_->setRemoteEstopReset(true);   // "Clear E-Stop" on the remote; the drive stays off until switched on

  receiver_->setDataReceivedCallback([this](const NodeAddr&, uint8_t, const void* data, uint8_t) {
    ctrlStats_[((const MControlPacket*)data)->primary ? 0 : 1].received(millis());
  });
  receiver_->setDataFinishedCallback([this](const NodeAddr& addr, uint8_t seqnum) { dataFinishedCB(addr, seqnum); });

  // Pairing, mixes (also those changed from a remote) and the channel survive restarts; BBRemotes saves them
  // by itself whenever they change. Uploading new firmware erases the MKR's flash, so pair the remotes again
  // once after that.
  // a state of another size (a BBRemotes update changed it) isn't loaded: the droid starts unpaired
  protocol_.setStorageFunctions(
    [](void* data, size_t size) { return bb::FlashStore::store.read(REMOTE_STATE_KEY, data, size) == int(size); },
    [](const void* data, size_t size) { return bb::FlashStore::store.write(REMOTE_STATE_KEY, data, size); });
  protocol_.restore();

  return Subsystem::initialize();
}

Result DODroid::start(ConsoleStream* stream) {
  leftMotorStatus_ = MOTOR_UNTESTED;
  rightMotorStatus_ = MOTOR_UNTESTED;
  servosOK_ = false;
  aerialsOK_ = false;
  driveMode_ = DRIVE_OFF;
  headIsOn_ = false;
  pitchAtRest_ = 0;
  lastLeftSeqnum_ = 255;
  lastRightSeqnum_ = 255;

  DOSound::sound.begin();
  imu_.setBusClock(I2C_CLOCK);
  imu_.begin(IMU_ADDR);
  DOBattStatus::batt.begin();

  //operationStatus_ = RES_OK;
  battWatch_.reset();
  operationStatus_ = selfTest();
  if(bb::Servos::servos.hasServoWithID(SERVO_HEAD_HEADING) || 
     bb::Servos::servos.hasServoWithID(SERVO_HEAD_PITCH) || 
     bb::Servos::servos.hasServoWithID(SERVO_HEAD_ROLL)) {
    LOG(LOG_INFO, "Head is on\n");
    headIsOn_ = true;
  } else {
    LOG(LOG_INFO, "Head is not on\n");
    headIsOn_ = false;
  }

  if(operationStatus_ == RES_DROID_VOLTAGE_TOO_LOW) {
    if(DOBattStatus::batt.voltage() < 1.0) {
      LOG(LOG_ERROR, "No power (%.fV), USB only!\n", DOBattStatus::batt.voltage());
      started_ = true;
      operationStatus_ = RES_OK;
      setLED(LED_STATUS, BLUE);
      return RES_OK;
    }
  } else if(operationStatus_ != RES_OK) {
    setLED(LED_STATUS, RED);
    setControlStrip(head::CONTROL_STRIP_ERROR, true);
    return operationStatus_;
  }

  setControlParameters();

  started_ = true;
  operationStatus_ = RES_OK;
  setLED(LED_STATUS, GREEN);
  setEyes(head::EYE_COLOR_WHITE, 10, 150, head::EYE_COLOR_WHITE, 10, 150);
  updateHead();
  showPixels();

  return operationStatus_;
}

Result DODroid::stop(ConsoleStream* stream) {
  (void) stream;
  started_ = false;
  operationStatus_ = RES_SUBSYS_NOT_STARTED;
  setLED(LED_STATUS, WHITE); 

  return RES_OK;
}

void DODroid::setControlParameters() {
  leftMotor_.setDeadband(params_.motorDeadband);
  rightMotor_.setDeadband(params_.motorDeadband);

  leftEncoder_.setMillimetersPerTick(WHEEL_CIRCUMFERENCE / WHEEL_TICKS_PER_TURN);
  leftEncoder_.setMode(bb::Encoder::INPUT_SPEED);
  leftEncoder_.setUnit(bb::Encoder::UNIT_MILLIMETERS);
  rightEncoder_.setMillimetersPerTick(WHEEL_CIRCUMFERENCE / WHEEL_TICKS_PER_TURN);
  rightEncoder_.setMode(bb::Encoder::INPUT_SPEED);
  rightEncoder_.setUnit(bb::Encoder::UNIT_MILLIMETERS);

  lSpeedController_.setControlParameters(params_.wheelKp, params_.wheelKi, params_.wheelKd);
  rSpeedController_.setControlParameters(params_.wheelKp, params_.wheelKi, params_.wheelKd);
  lSpeedController_.setIBounds(-255, 255);
  rSpeedController_.setIBounds(-255, 255);
  lSpeedController_.reset();
  rSpeedController_.reset();

  balanceController_.setControlParameters(params_.balKp, params_.balKi, params_.balKd);
  balanceController_.setRamp(0);
  balanceController_.setErrorDeadband(-1.0, 1.0);
  balanceController_.reset();
  velOutput_.setAcceleration(params_.accel);
  velOutput_.setMaxSpeed(params_.maxSpeed);
  heading_.setParameters(params_.headingKp, params_.headingKd, WHEEL_DISTANCE);
  velOutput_.setHeadingControl(&heading_);

  autoPosController_.setControlParameters(params_.autoPosKp, params_.autoPosKi, params_.autoPosKd);
  posController_.setControlParameters(params_.posKp, params_.posKi, params_.posKd);
}

Result DODroid::step() {
  protocol_.step();
  bb::FlashStore::store.step();   // writes changes to flash shortly after the last one

  unsigned long seqnum = Runloop::runloop.getSequenceNumber();
#if SD_CARD_CHECK
  static unsigned long lastSDCardCheck = millis();
#endif

  // Look for battery undervoltage, about 4 times a second (also without an IMU)
  if((seqnum % 25) == 0 && stepPowerProtect() != RES_OK) return operationStatus_;

  // We're broken; still send out the state packet.
  if(!imu_.available() || !DOBattStatus::batt.available()) {
    if((seqnum % 4) == 0) {
      sendTelemetry();
    }
    bool report = (seqnum % 100) == 0;   // about once a second, so the console stays usable
    if(!imu_.available()) {
      if(report) LOG(LOG_FATAL, "IMU missing - critical error\n");
      if(driveMode_ != DRIVE_OFF) switchDrive(DRIVE_OFF);   // stays off when the IMU comes back
      leftMotor_.set(0);
      rightMotor_.set(0);
      imu_.update();                     // looks for it again
    }
    if(!DOBattStatus::batt.available()) {
      if(report) LOG(LOG_FATAL, "Battery missing - critical error\n");
      leftMotor_.set(0);
      rightMotor_.set(0);
    }
    
    return RES_SUBSYS_HW_DEPENDENCY_MISSING;
  }

  // Check if SD card was changed: every second while there is one (to notice its removal), every 10 s without
  // (each check blocks for up to ~200 ms if the DFPlayer doesn't answer).
  // Off for now because of that blocking: a card is only looked for at startup. TODO: check without blocking.
#if SD_CARD_CHECK
  unsigned long sdCheckInterval = DOSound::sound.sdCardInserted() ? 1000 : 10000;
  if(WRAPPEDDIFF(millis(), lastSDCardCheck, ULONG_MAX) > sdCheckInterval && driveMode_ == DRIVE_OFF) {
    Runloop::runloop.excuseOverrun();
    DOSound::sound.checkSDCard();
    lastSDCardCheck = millis();
  }
#endif

  // Encoder and IMU updates are needed for everything, so we do them here.
  leftEncoder_.update();  
  rightEncoder_.update();  
  imu_.update();
  updateOdometry();
  updateHeading();
  syncHeadCam();

  // We only run head and drive control at 50Hz
  if((seqnum % 2) == 0) {
    stepHead();
  } else {
    // stepDrive() takes less time than stepHead()
    stepDrive();
    updateHead();
  }

  if((seqnum % 4) == 0) {
    sendTelemetry();
    DOSound::sound.setVolume(remVol_*30);
    if(Servos::servos.isStarted()) setLED(LED_STATUS, GREEN, false);
    else setLED(LED_STATUS, YELLOW, false);
  }

  showPixels();

  return RES_OK;
}

bb::Result DODroid::stepPowerProtect() {
  if((Runloop::runloop.getSequenceNumber() % 100) == 0) DOBattStatus::batt.updateCurrent();
  if(!DOBattStatus::batt.updateVoltage()) return RES_OK;
  if(!battWatch_.update(DOBattStatus::batt.voltage(), millis())) return RES_OK;

  // CRITICAL: switch everything off (except the neck servo, so that we don't drop the head) until a restart.
  // With this operation status the runloop calls stepIfNotStarted() from now on: no drive or head control, but
  // radio, telemetry, E-stop and console keep working.
  Runloop::runloop.excuseOverrun();
  switchDrive(DRIVE_OFF);
  leftMotor_.set(0);
  rightMotor_.set(0);
  bb::Servos::servos.switchTorque(SERVO_HEAD_PITCH, false);
  bb::Servos::servos.switchTorque(SERVO_HEAD_HEADING, false);
  bb::Servos::servos.switchTorque(SERVO_HEAD_ROLL, false);
  setLED(LED_STATUS, RED);
  operationStatus_ = RES_DROID_VOLTAGE_TOO_LOW;
  reportPowerLock();
  return operationStatus_;
}

void DODroid::reportPowerLock() {
  Runloop::runloop.excuseOverrun();
  DOSound::sound.playFolder(1, SystemSounds::VOLTAGE_TOO_LOW, true);   // playSystemSound() would block for 1.2 s
  LOG(LOG_ERROR, "Voltage too low (%.1fV), drive and head are off until a restart\n", DOBattStatus::batt.voltage());
}

bb::Result DODroid::stepHead() {
  if(estopLatched()) return RES_OK;   // the servos hold their last position

  float p, r, h, dr, dp, dh, ax, ay, az;
  imu_.getFilteredPRH(p, r, h);
  imu_.getAccelMeasurement(ax, ay, az);
  imu_.getGyroMeasurement(dp, dr, dh);

  LOG(LOG_DEBUG, "R:%f P:%f H:%f AX:%f AY:%f AZ:%f DR:%f DP:%f DH:%f\n", r, p, h, ax, ay, az, dr, dp, dh);

  float speed = (leftEncoder_.presentSpeed() + rightEncoder_.presentSpeed())/2;
  float speedSP = velOutput_.goalVelocity();
  float accelSP = (speedSP-speed);
  if(speedSP == 0) accelSP = 0;

  if(servosOK_ /*&& headIsOn_*/) {
    float nod = params_.faNeckIMUAccel*ax + params_.faNeckSPAccel*accelSP + params_.faNeckSpeed*speed;
    if(speedSP < 0) nod += params_.faNeckSpeedSP*speedSP/2;
    else nod += params_.faNeckSpeedSP*speedSP;

    lean_ = leanFilter_.filter(-1 * remLean_ * params_.neckRange);
    if(headIsOn_) {
      balanceController_.setGoal(params_.leanHeadToBody*lean_-pitchAtRest_);
    }
    nod += lean_ + pitchAtRest_;

    // Moving the neck with the body pitch only works with a head counterweight: without one, the head's motion
    // pitches the body, which moves the neck again -- the droid oscillates.
    float neck = nod;
    if(HEAD_COUNTERWEIGHT) neck += params_.faNeckIMUPitch*p;
    neck = constrain(neck, -params_.neckRange, params_.neckRange);
    bb::Servos::servos.setGoalPos(SERVO_NECK, 180 + neck);

    const float remote[] = {remP_*180.0f, remR_*180.0f, remH_*180.0f};
    const float range[] = {params_.headPitchRange, params_.headRollRange, params_.headHeadingRange};
    headMove_.update(remote, range, params_.faHeadAnnealDelay, params_.faHeadAnnealTime, millis());

    float headPitch = -nod;
    headPitch += headMove_.angle(DOHeadMove::PITCH);
    headPitch += params_.faHeadPitchSpeedSP*speedSP;
    bb::Servos::servos.setGoalPos(SERVO_HEAD_PITCH, 180 + headPitch);
    bb::Servos::servos.setGoalPos(SERVO_HEAD_HEADING, 180.0 + params_.faHeadHeadingTurn * dh + headMove_.angle(DOHeadMove::HEADING));
    bb::Servos::servos.setGoalPos(SERVO_HEAD_ROLL, 180.0 - params_.faHeadRollTurn * dh + headMove_.angle(DOHeadMove::ROLL));
  } else {
    bb::Servos::servos.setGoalPos(SERVO_NECK, 180);
  }
    
  if(aerialsOK_) {
    float aer = 90 + params_.aerialOffset + speedSP*params_.faAerialSpeedSP;

    aer = constrain(aer, 0, 180);
    setAerials(constrain(aer + remAerial1_*params_.aerialAnim, 0, 180), 
               constrain(aer + remAerial2_*params_.aerialAnim, 0, 180),
               constrain(aer + remAerial3_*params_.aerialAnim, 0, 180));

    int eyePosInt = 150 + uint8_t(100.0*(speed / params_.maxSpeed)) + eyesOffset_;
    if(speed<0) eyePosInt = 150 + eyesOffset_;

    uint8_t eyePos = constrain(eyePosInt, 0, 255);
    uint8_t eyeSize = 10 - uint8_t(8.0*(speed / params_.maxSpeed));
    setEyes(head::EYE_COLOR_WHITE, eyeSize, eyePos, head::EYE_COLOR_WHITE, eyeSize, eyePos);

    // updateHead() is done in step(), in the stepDrive() part of the loop, for performance reasons
    // updateHead();
  }
  
  return RES_OK;
}

void DODroid::updateHeading() {
  unsigned long now = micros();
  float dt = headingLastUS_ == 0 ? 0.0f : (now - headingLastUS_) / 1e6f;
  headingLastUS_ = now;
  if(!imu_.available() || dt <= 0 || dt > 0.5f) return;
  float p, r, h, dp, dr, dh;
  imu_.getFilteredPRH(p, r, h);
  imu_.getGyroMeasurement(dp, dr, dh);
  heading_.update(dh, p, r, leftEncoder_.presentPosition(true), rightEncoder_.presentPosition(true), dt);
}

bb::Result DODroid::stepDrive() {
  if(estopLatched()) {
    leftMotor_.brake(255);   // set(0) would let the wheels roll
    rightMotor_.brake(255);
    return RES_OK;
  }

  if(EPSILON(remVel_) && EPSILON(remTurn_) && params_.autoPosControl == true) { 
      if(WRAPPEDDIFF(millis(), msSinceDriveInput_, ULONG_MAX) > 500 && 
          driveMode_ == DRIVE_VEL) {
        bb::printf("No input - switching to auto pos\n");
        switchDrive(DRIVE_AUTO_POS);
      }
    } else {
      if(driveMode_ == DRIVE_AUTO_POS) { // We have drive input - switch to velocity control modex
        switchDrive(DRIVE_VEL);
      }
      msSinceDriveInput_ = millis();
    }

  if(driveMode_ == DRIVE_VEL) {
    float vel = remVel_, rot = remTurn_;

    vel = constrain(vel * params_.maxSpeed * params_.speedAxisGain, -params_.maxSpeed, params_.maxSpeed);
    rot = constrain(rot * params_.maxSpeed * params_.rotAxisGain, -params_.maxSpeed, params_.maxSpeed);

    velOutput_.setGoalVelocity(vel);
    velOutput_.setGoalRotation(rot);
  } else if(driveMode_ == DRIVE_POS) {
    float posDelta = remPos_ * 1000; // FIXME - should be a constant
    posController_.setGoal(posControllerZero_ + posDelta);
  }


  if(driveMode_ != DRIVE_OFF && leftMotorStatus_ == MOTOR_OK && rightMotorStatus_ == MOTOR_OK) {
    balanceController_.update();
    lSpeedController_.update();
    rSpeedController_.update();
    if(driveMode_ == DRIVE_POS) posController_.update();
    else if(driveMode_ == DRIVE_AUTO_POS) autoPosController_.update();
  } else {
    leftMotor_.set(0);
    rightMotor_.set(0);
  }
  return RES_OK;
}

bb::Result DODroid::stepIfNotStarted() {
  protocol_.step();
  bb::FlashStore::store.step();
  if(battWatch_.locked()) {
    leftMotor_.set(0);
    rightMotor_.set(0);
    if((Runloop::runloop.getSequenceNumber() % 500) == 0) reportPowerLock();   // every 5 s
  }
  imu_.update();
  leftEncoder_.update();
  rightEncoder_.update();
  if((Runloop::runloop.getSequenceNumber() % 4) == 0) {
    sendTelemetry();
  }
  if((Runloop::runloop.getSequenceNumber() % 100) == 0 && DOBattStatus::batt.available()) {
    DOBattStatus::batt.updateVoltage();
    DOBattStatus::batt.updateCurrent();
  }

  showPixels();

  return RES_OK;
}

void DODroid::primaryDriveButtonCB(float val) {
  static bool wasPressed = false;
  if(wasPressed == false && val > 0.5) {
    wasPressed = true;

    if(driveMode_ == DRIVE_OFF) {
      bb::printf("Primary btn - Switching to vel\n");
      switchDrive(DRIVE_VEL);
    } else switchDrive(DRIVE_OFF);
  } else if(wasPressed == true && val < 0.5) {
    wasPressed = false;
  }
}

void DODroid::secondaryDriveButtonCB(float val) {
  static bool wasPressed = false;
  if(wasPressed == false && val > 0.5) {
    wasPressed = true;

    if(driveMode_ != DRIVE_POS) {
      bb::printf("Secondary btn - switching to pos\n");
      switchDrive(DRIVE_POS);
    } else switchDrive(DRIVE_OFF);
  } else if(wasPressed == true && val < 0.5) {
    bb::printf("2 Released now\n", val);
    wasPressed = false;
  }
}

void DODroid::playSoundCB(float val, uint8_t folder) {
  if(playFolderBtnPressed_[folder] == false && val > 0.5) {
    playFolderBtnPressed_[folder] = true;

    DOSound::sound.playFolderNext(folder);
  } else if(playFolderBtnPressed_[folder] == true && val < 0.5) {
    bb::printf("%d Released now\n", folder);
    playFolderBtnPressed_[folder] = false;
  }
}

void DODroid::commTimeoutCB(Protocol* proto, float seconds) {
  if(driveMode_ != DRIVE_OFF) {
    LOG(LOG_ERROR, "No primary control packet since %f seconds - switching drive system off\n", seconds);
    switchDrive(DRIVE_OFF);
  }
  setLED(LED_COMM, RED, false);
}

// E-stop: freeze. D-O stands without balancing, so the drive goes off; stepDrive() brakes the wheels and stepHead()
// leaves the servos where they are while the E-stop is latched. The drive stays off after the reset.
void DODroid::estopCB() {
  LOG(LOG_ERROR, "E-stop - freezing. \"d-o estop reset\" or the remote's droid menu clears it\n");
  switchDrive(DRIVE_OFF);
}

bool DODroid::estopLatched() {
  return receiver_ != nullptr && receiver_->estopLatched();
}

void DODroid::dataFinishedCB(const NodeAddr& addr, uint8_t seqnum) {
  static unsigned long last = millis();
  static unsigned long flashDelay = 250;
  static bool on = false;

  if(on == false && WRAPPEDDIFF(millis(), last, ULONG_MAX) > flashDelay) {
    on = true;
    setLED(LED_COMM, WHITE, false);
    last = millis();
  } else if(on == true && WRAPPEDDIFF(millis(), last, ULONG_MAX) > flashDelay) {
    on = false;
    setLED(LED_COMM, OFF, false);
    last = millis();
  }
}

void DODroid::switchDrive(DriveMode mode) {
  if(mode != DRIVE_OFF && estopLatched()) {
    LOG(LOG_ERROR, "E-stop latched, drive stays off\n");
    return;
  }
  if(mode != DRIVE_OFF && battWatch_.locked()) {
    LOG(LOG_ERROR, "Battery too low, drive stays off\n");
    return;
  }
  if(mode != DRIVE_OFF && !imu_.available()) {
    LOG(LOG_ERROR, "No IMU, drive stays off\n");
    return;
  }

  lSpeedController_.reset();
  lSpeedController_.setGoal(0);
  rSpeedController_.reset();
  rSpeedController_.setGoal(0);
  balanceController_.reset();
  balanceController_.setGoal(-pitchAtRest_);
  autoPosController_.reset();
  autoPosController_.setPresentAsGoal();
  posController_.reset();
  posController_.setPresentAsGoal();
  posControllerZero_ = posController_.present();

  if(driveMode_ == DRIVE_OFF) velOutput_.reset();

  driveMode_ = mode;
  switch(driveMode_) {
    case DRIVE_OFF: 
      setLED(LED_DRIVE, OFF, false);
      setControlStrip(head::CONTROL_STRIP_OFF, true);
      LOG(LOG_INFO, "Switched drive mode to off.\n");
      break;
    
    case DRIVE_VEL: 
      setLED(LED_DRIVE, GREEN, false);
      setControlStrip(head::CONTROL_STRIP_VEL, true);
      LOG(LOG_INFO, "Switched drive mode to velocity.\n");
      break;

    case DRIVE_POS: 
      setLED(LED_DRIVE, YELLOW, false);
      setControlStrip(head::CONTROL_STRIP_MAN_POS, true);
      LOG(LOG_INFO, "Switched drive mode to position.\n");
      break;

    case DRIVE_AUTO_POS:
    default: 
      setLED(LED_DRIVE, BLUE, false);
      setControlStrip(head::CONTROL_STRIP_AUTO_POS, true);
      LOG(LOG_INFO, "Switched drive mode to auto_position.\n");
      break;
  }
}

String DODroid::statusLine() {
  String str = bb::Subsystem::statusLine();
  str += ", batt: ";
  if(DOBattStatus::batt.available()) {
    str = str + DOBattStatus::batt.voltage() + "V " + DOBattStatus::batt.current() + "mA";
  } else {
    str += "not available";
  }

  if(Servos::servos.isStarted()) str += ", servos OK";
  else str += ", servos not started";

  str += ", motors: ";

  leftEncoder_.update();
  if(leftMotorStatus_ == MOTOR_OK) str += "L OK";
  else str = str + "L Err " + leftMotorStatus_;

  rightEncoder_.update();
  if(rightMotorStatus_ == MOTOR_OK) str += ", R OK";
  else str = str + ", R Err " + rightMotorStatus_;

  if(imu_.available()) str = str + ", IMU OK";
  else str = str + ", IMU Error";  

  if(estopLatched()) str += ", E-STOP latched";
  if(battWatch_.locked()) str += ", battery too low, locked";

  return str;
}

void DODroid::printExtendedStatus(ConsoleStream *stream) {
  stream->printf("Started: %s\n", started_?"yes":"no");
  stream->printf("Operation status: %s\n", errorMessage(operationStatus_));

  stream->printf("Control packets received since the last status:\n");
  float secs = (millis() - ctrlStatsSinceMS_) / 1000.0f;
  for(int i=0; i<2; i++) {
    const CtrlStats& c = ctrlStats_[i];
    stream->printf("\t%s remote: %lu, %.1f per second, longest gap %lu ms, %lu gaps over 100 ms\n", i == 0 ? "Primary" : "Secondary",
                   c.count, secs > 0 ? c.count/secs : 0.0f, c.maxGapMS, c.lateCount);
    ctrlStats_[i] = CtrlStats();
  }
  ctrlStatsSinceMS_ = millis();
  stream->printf("Damaged packets from the XBee since startup: %lu\n", protocol_.damagedFrames());
  stream->printf("Head/Move: %s\n", headMove_.held() ? "held" : "not held");

  stream->printf("Motors:\n");
  leftEncoder_.update();
  if(leftMotorStatus_ == MOTOR_OK) stream->printf("\tLeft OK, encoder %f\n", leftEncoder_.presentPosition());
  else stream->printf("\tLeft status: %s, encoder at %.2fmm\n", motorStatusToString(leftMotorStatus_), leftEncoder_.presentPosition());
  rightEncoder_.update();
  if(rightMotorStatus_ == MOTOR_OK) stream->printf("\tRight OK, encoder %f\n", rightEncoder_.presentPosition());
  else stream->printf("\tRight status: %s, encoder at %.2fmm\n", motorStatusToString(rightMotorStatus_), rightEncoder_.presentPosition());

  float p, r, h, ax, ay, az;
  imu_.getFilteredPRH(p, r, h);
  imu_.getAccelMeasurement(ax, ay, az);
  stream->printf("IMU:\n");
  stream->printf("\tPitch %.2f Roll %.2f Heading %.2f\n", p, r, h);
  stream->printf("\tAx %.2f Ay %.2f Az %.2f\n", ax, ay, az);
  stream->printf("\tFailed reads %lu, bus resets %lu, dropouts %lu\n", imu_.failedReadsTotal(), imu_.busResets(), imu_.dropouts());

  DOBattStatus::batt.updateCurrent();
  DOBattStatus::batt.updateVoltage();
  stream->printf("Battery: %.2fmA, %.2fV\n", DOBattStatus::batt.current(), DOBattStatus::batt.voltage());
}

Result DODroid::handleConsoleCommand(const std::vector<String>& words, ConsoleStream *stream) {
  if(words.size() == 0) return RES_CMD_UNKNOWN_COMMAND;

  if(words[0] == "selftest") {
    if(words.size() != 1) return RES_CMD_INVALID_ARGUMENT_COUNT;
    if(estopLatched() || battWatch_.locked()) return RES_CMD_FAILURE;   // it moves the wheels and the head
    Runloop::runloop.excuseOverrun();
    return selfTest(stream);
  } 
  
  else if(words[0] == "play_sound") {
    if(words.size() == 1 || words.size() > 3) return RES_CMD_INVALID_ARGUMENT_COUNT;
    if(words.size() == 2) {
      bool retval = DOSound::sound.playSound(words[1].toInt());
      if(retval == false) stream->printf("Error\n");      
    } if(words.size() == 3) {
      bool retval = DOSound::sound.playFolder((unsigned int)(words[1].toInt()), words[2].toInt());
      if(retval == false) stream->printf("Error\n");
    }
    return RES_OK;
  }

  else if(words[0] == "drive") {
    if(words.size() != 2) return RES_CMD_INVALID_ARGUMENT_COUNT;
    if(words[1] == "off") {
      switchDrive(DRIVE_OFF);
      return RES_OK;
    } else if(words[1] == "pos") {
      switchDrive(DRIVE_POS);
      return RES_OK;
    } else if(words[1] == "vel") {
      switchDrive(DRIVE_VEL);
      return RES_OK;
    } else return RES_CMD_INVALID_ARGUMENT;
  }

  else if(words[0] == "estop") {
    if(receiver_ == nullptr) return RES_SUBSYS_RESOURCE_NOT_AVAILABLE;
    if(words.size() > 2) return RES_CMD_INVALID_ARGUMENT_COUNT;
    if(words.size() == 2) {
      if(words[1] != "reset") return RES_CMD_INVALID_ARGUMENT;
      receiver_->resetEstop(); // the sticks must be centred once before they drive again
    }
    stream->printf("E-stop %s\n", receiver_->estopLatched() ? "latched" : "not latched");
    return RES_OK;
  }

  else if(words[0] == "set_aerials") {
    if(words.size() == 2) {
      float angle = words[1].toFloat();
      if(setAerials(angle, angle, angle) == true) return RES_OK;
      return RES_CMD_FAILURE;
    } else if(words.size() == 4) {
      float a1 = words[1].toFloat(), a2 = words[2].toFloat(), a3 = words[3].toFloat();
      if(setAerials(a1, a2, a3) == true) return RES_OK;
      return RES_CMD_FAILURE;
    }

    return RES_CMD_INVALID_ARGUMENT_COUNT;
  }
  
  return bb::Subsystem::handleConsoleCommand(words, stream);
}

void DODroid::registerParameters() {
  using bb::rmt::ParameterGroup;
  using bb::rmt::ParameterRegistry;

  ParameterGroup& servos = ParameterRegistry::global().group("Servos");
  servos.add("neck_range", params_.neckRange).help("Neck servo movement range, degrees");
  servos.add("neck_offset", params_.neckOffset).help("Neck servo offset, degrees");
  servos.add("roll_range", params_.headRollRange).help("Head roll servo movement range, degrees");
  servos.add("roll_offset", params_.headRollOffset).help("Head roll servo offset, degrees");
  servos.add("pitch_range", params_.headPitchRange).help("Head pitch servo movement range, degrees");
  servos.add("pitch_offset", params_.headPitchOffset).help("Head pitch servo offset, degrees");
  servos.add("heading_range", params_.headHeadingRange).help("Head heading servo movement range, degrees");
  servos.add("heading_offset", params_.headHeadingOffset).help("Head heading servo offset, degrees");

  ParameterGroup& drive = ParameterRegistry::global().group("Drive");
  drive.add("deadband", params_.motorDeadband).range(0, 255).help("Deadband for drive motors");
  drive.add("wheel_kp", params_.wheelKp).help("Proportional constant for wheel speed PID controller");
  drive.add("wheel_ki", params_.wheelKi).help("Integrative constant for wheel speed PID controller");
  drive.add("wheel_kd", params_.wheelKd).help("Derivative constant for wheel speed PID controller");
  drive.add("accel", params_.accel).help("Acceleration, mm/s^2");
  drive.add("max_speed", params_.maxSpeed).min(0).help("Maximum speed, mm/s (only honored in speed control mode)");
  drive.add("speed_axis_gain", params_.speedAxisGain).help("Gain for controller speed axis");
  drive.add("rot_axis_gain", params_.rotAxisGain).help("Gain for controller rot axis");
  drive.add("heading_kp", params_.headingKp).min(0).help("Heading control: turn rate per heading error, 1/s");
  drive.add("heading_kd", params_.headingKd).min(0).help("Heading control: gain on the turn rate error");

  ParameterGroup& balance = ParameterRegistry::global().group("Balance");
  balance.add("kp", params_.balKp).help("Proportional constant for balance PID controller");
  balance.add("ki", params_.balKi).help("Integrative constant for balance PID controller");
  balance.add("kd", params_.balKd).help("Derivative constant for balance PID controller");
  balance.add("lean_head_to_body", params_.leanHeadToBody).help("Lean multiplier to counter head motion with body motion");

  ParameterGroup& pos = ParameterRegistry::global().group("Position");
  pos.add("auto_control", params_.autoPosControl).help("Automatically switch to position control");
  pos.add("auto_kp", params_.autoPosKp).help("Proportional constant for auto position PID controller");
  pos.add("auto_ki", params_.autoPosKi).help("Integrative constant for auto position PID controller");
  pos.add("auto_kd", params_.autoPosKd).help("Derivative constant for auto position PID controller");
  pos.add("kp", params_.posKp).help("Proportional constant for position PID controller");
  pos.add("ki", params_.posKi).help("Integrative constant for position PID controller");
  pos.add("kd", params_.posKd).help("Derivative constant for position PID controller");

  ParameterGroup& aerials = ParameterRegistry::global().group("Aerials");
  aerials.add("offset", params_.aerialOffset).help("Offset for aerials, degrees");
  aerials.add("anim", params_.aerialAnim).help("Animation angle for aerials, degrees");

  ParameterGroup& fa = ParameterRegistry::global().group("FreeAnim");
  fa.add("neck_imu_pitch", params_.faNeckIMUPitch).help("Neck on IMU pitch");
  fa.add("neck_imu_accel", params_.faNeckIMUAccel).help("Neck on IMU acceleration");
  fa.add("neck_sp_accel", params_.faNeckSPAccel).help("Neck on acceleration setpoint");
  fa.add("neck_speed", params_.faNeckSpeed).help("Neck on wheel speed");
  fa.add("neck_speed_sp", params_.faNeckSpeedSP).help("Neck on wheel speed setpoint");
  fa.add("head_pitch_spd_sp", params_.faHeadPitchSpeedSP).help("Head pitch on wheel speed setpoint");
  fa.add("head_roll_turn", params_.faHeadRollTurn).help("Head roll on turn speed");
  fa.add("head_heading_turn", params_.faHeadHeadingTurn).help("Head heading on turn speed");
  fa.add("aerial_speed", params_.faAerialSpeedSP).help("Aerial position on wheel speed setpoint");
  fa.add("head_anneal_time", params_.faHeadAnnealTime).help("Time for the head axes to return to 0 after Head/Move ends, s");
  fa.add("head_anneal_delay", params_.faHeadAnnealDelay).help("Delay before the head returns to 0 after Head/Move ends, s");
}

void DODroid::applyParameters() {
  setControlParameters();
  bb::Servos::servos.setOffset(SERVO_NECK, params_.neckOffset);
  bb::Servos::servos.setOffset(SERVO_HEAD_PITCH, params_.headPitchOffset);
  bb::Servos::servos.setOffset(SERVO_HEAD_HEADING, params_.headHeadingOffset);
  bb::Servos::servos.setOffset(SERVO_HEAD_ROLL, params_.headRollOffset);

  bb::Servos::servos.setRange(SERVO_NECK, 180-params_.neckRange, 180+params_.neckRange);
  bb::Servos::servos.setRange(SERVO_HEAD_PITCH, 180-params_.headPitchRange, 180+params_.headPitchRange);
  bb::Servos::servos.setRange(SERVO_HEAD_HEADING, 180-params_.headHeadingRange, 180+params_.headHeadingRange);
  bb::Servos::servos.setRange(SERVO_HEAD_ROLL, 180-params_.headRollRange, 180+params_.headRollRange);
}

Result DODroid::sendTelemetry() {
  Telemetry telem{}; // zeroed: fields not set below must not carry stack garbage (estopLatched did)

  telem.overallStatus = (operationStatus_ == RES_OK && imu_.available()) ? Telemetry::STATUS_OK : Telemetry::STATUS_ERROR;

  if(DOBattStatus::batt.available() == false) {
    telem.batteryStatus = Telemetry::STATUS_ERROR;
    telem.batteryVoltage = 0;
  } else {
    if(battWatch_.locked()) telem.batteryStatus = Telemetry::STATUS_ERROR;
    else if(DOBattStatus::batt.voltage() < 3.0 || battWatch_.warning()) telem.batteryStatus = Telemetry::STATUS_DEGRADED;
    else telem.batteryStatus = Telemetry::STATUS_OK;

    telem.batteryVoltage = DOBattStatus::batt.voltage();
    telem.batteryCurrent = DOBattStatus::batt.current();
  }

  if(leftMotorStatus_ == MOTOR_OK && rightMotorStatus_ == MOTOR_OK) {
    telem.driveStatus = Telemetry::STATUS_OK;
  } else {
    telem.driveStatus = Telemetry::STATUS_ERROR;
  }

  if(!Servos::servos.isStarted()) {
    telem.servoStatus = Telemetry::STATUS_ERROR;
  } else if(Servos::servos.hasServoWithID(SERVO_NECK)) {
    if(Servos::servos.hasServoWithID(SERVO_HEAD_HEADING) &&
       Servos::servos.hasServoWithID(SERVO_HEAD_PITCH) &&
       Servos::servos.hasServoWithID(SERVO_HEAD_ROLL)) {
      telem.servoStatus = Telemetry::STATUS_OK;
    } else {
      telem.servoStatus = Telemetry::STATUS_DEGRADED;
    }
  }

  // drive mode
  switch(driveMode_) {
  case DRIVE_VEL:
    telem.driveMode = Telemetry::DRIVE_VEL;
    break;
  case DRIVE_AUTO_POS:
    telem.driveMode = Telemetry::DRIVE_AUTO_POS;
    break;
  case DRIVE_POS:
    telem.driveMode = Telemetry::DRIVE_POS;
    break;
  case DRIVE_OFF:
  default:
    telem.driveMode = Telemetry::DRIVE_OFF;
    break;
  }

  if(imu_.available()) {
    imu_.getFilteredPRH(telem.imuPitch, telem.imuRoll, telem.imuHeading);
  } else {
    telem.imuPitch = telem.imuRoll = telem.imuHeading = 0;
  }

  // Speed in m/s
  telem.speed = ((leftEncoder_.present() + rightEncoder_.present())/2) / 1000;

  if(protocol_.sendTelemetry(telem) == true) return RES_OK;
  return RES_SUBSYS_COMM_ERROR;
}

bool DODroid::setAerials(uint8_t a1, uint8_t a2, uint8_t a3, bool update) {
  //if(aerialsOK_ == false) return false;
  headParameters_.servoSetpoints[0] = a1;
  headParameters_.servoSetpoints[1] = a2;
  headParameters_.servoSetpoints[2] = a3;
  if(update) return updateHead();
  return true;
}

bool DODroid::setEyes(uint8_t lCol, uint8_t lSize, uint8_t lPos, uint8_t rCol, uint8_t rSize, uint8_t rPos, bool update) {
  headParameters_.eyes[0] = lCol | lSize;
  headParameters_.eyes[1] = rCol | rSize;
  headParameters_.eyePos[0] = lPos;
  headParameters_.eyePos[1] = rPos;
  if(update) return updateHead();
  return true;
}

bool DODroid::setControlStrip(uint8_t strip, bool update) {
  headParameters_.control = strip | 1 << head::CONTROL_AUTOBLINK_SHIFT | 4;
  if(update) return updateHead();
  return true;
}

bool DODroid::updateHead() {
  if(!aerialsOK_) return false;

  Wire.beginTransmission(AERIAL_ADDR);
  Wire.write(0);
  Wire.write((uint8_t*)(&headParameters_), sizeof(headParameters_));
  int retval = Wire.endTransmission();
  if(retval == 0) return true;
  LOG(LOG_ERROR, "Error %d setting control strip\n", retval);
  return false;
}


bool DODroid::getAerials(uint8_t& a1, uint8_t& a2, uint8_t& a3) {
  if(aerialsOK_ == false) return false;
  int timeout;

  Wire.beginTransmission(AERIAL_ADDR);
  Wire.write(0);
  Wire.endTransmission();

  Wire.requestFrom(AERIAL_ADDR, 3);

  for(timeout=100; timeout>0 && !Wire.available(); timeout--);
  if(timeout < 0) return false;
  a1 = Wire.read();

  for(timeout=100; timeout>0 && !Wire.available(); timeout--);
  if(timeout < 0) return false;
  a2 = Wire.read();

  for(timeout=100; timeout>0 && !Wire.available(); timeout--);
  if(timeout < 0) return false;
  a3 = Wire.read();

  return true;
}

// show() blocks all interrupts for 90 us, long enough to lose a byte from the XBee (one every 43 us at 230400 bps) and with
// it a packet. So only when something changed, not in every cycle.
void DODroid::showPixels() {
  bool changed = false;
  for(int i=0; i<3; i++) {
    uint32_t c = statusPixels_.getPixelColor(i);
    if(c != shownPixels_[i]) { shownPixels_[i] = c; changed = true; }
  }
  if(changed) statusPixels_.show();
}

Result DODroid::setLED(WhichLED which, uint8_t r, uint8_t g, uint8_t b, bool autoshow) {
  statusPixels_.setPixelColor(int(which), r, g, b);
  if(autoshow) showPixels();
  return RES_OK;
}

Result DODroid::setLED(WhichLED which, WhatColor color, bool autoshow) {
  switch(color) {
    case RED: return setLED(which, 255, 0, 0, autoshow); break;
    case GREEN: return setLED(which, 0, 255, 0, autoshow); break;
    case BLUE: return setLED(which, 0, 0, 255, autoshow); break;
    case YELLOW: return setLED(which, 255, 255, 0, autoshow); break;
    case WHITE: return setLED(which, 255, 255, 255, autoshow); break;
    case OFF: default: return setLED(which, 0, 0, 0, autoshow); break;
  }
  return RES_COMMON_NOT_IN_LIST;
}

void DODroid::setLEDBrightness(uint8_t brightness) {
  statusPixels_.setBrightness(brightness);
  statusPixels_.show();
}