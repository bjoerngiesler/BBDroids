#if !defined(BB8_H)
#define BB8_H

#include <LibBB.h>
#include <LibBBRemotes.h>
#include <Adafruit_NeoPixel.h>

#include "BB8Config.h"
#include "BB8Controllers.h"

using namespace bb;
using namespace bb::rmt;

// Radio for the remotes and Monaco Deck, chosen at build time (env in platformio.ini):
// 0 = XBee (default), 1 = Monaco over UDP on the MKR's Wi-Fi. Both builds have the Wi-Fi console and firmware
// updates over Wi-Fi (LibBB WifiServer).
#if !defined(BB8_RADIO_WIFI)
#define BB8_RADIO_WIFI 0
#endif

// BB8_AUTOTUNE=1 (default): the autotune for drive loop, balance and roll (console "bb8 autotune", BB8Autotune.h),
// about 8 KB of flash; 0 leaves it out
#if !defined(BB8_AUTOTUNE)
#ifndef BB8_AUTOTUNE
#define BB8_AUTOTUNE 1
#endif
#endif
#if BB8_AUTOTUNE
#include "BB8Autotune.h"
void bb8AutotuneLog(const char* line);   // the autotune's log lines, to all consoles
#endif

class BB8: public Subsystem {
public:
  void setServoParameters();   // also Servos' reconfigure callback (after "servos start" / a servo reboot)
  static BB8 bb8;
  static BB8Params params_;

  typedef enum {
    MODE_OFF,
    MODE_ROLL_CONTROL_ONLY,
    MODE_SPEED_CONTROL_ONLY,
    MODE_SPEED_ROLL_CONTROL,
    MODE_POS_CONTROL,
    MODE_KIOSK,
    MODE_CALIB
  } Mode;

  BB8();
  virtual Result initialize(Uart* remoteUart);
	virtual Result start(ConsoleStream *stream = NULL);
  virtual Result stop(ConsoleStream *stream = NULL);
	virtual Result step();
  virtual Result stepIfNotStarted();
  virtual Result stepDriveMotor();
  virtual Result stepRollMotor();
  virtual Result stepDome();
  virtual Result setMode(Mode mode);

  Result selfTest(ConsoleStream *stream = NULL);
  Result servoTest(ConsoleStream *stream = NULL);
  //! Drive motor (encoder ticks, direction) and yaw motor (rotation seen by the gyro). Returns an error if the drive
  //! motor fails; the yaw motor only warns. Needs motor power.
  Result motorTest(ConsoleStream *stream = NULL);
  float rollSpeedScale();
  float rollCurLimit();     // body_roll_cur_max, derated by the roll servo's temperature
  void stepRollTemperature();
  int rollTemp_ = -1;
  float rollCurApplied_ = 0;
  bool rollDerated_ = false;
  unsigned long rollTempMillis_ = 0;
  //! Bench test: one motor PWM 0 -> maxPwm -> 0, printing encoder, gyro yaw and current. No voltage check.
  void rampTest(bool yaw, int maxPwm, ConsoleStream *stream);

  virtual void printExtendedStatus(ConsoleStream *stream = NULL);

    enum DriveMode {
    DRIVE_OFF      = 0,
    DRIVE_VEL      = 1,
    DRIVE_POS      = 2,
    DRIVE_AUTO_POS = 3
  };

  void switchDrive(DriveMode mode);
  bool isDriveOn() { return driveMode_ != DRIVE_OFF; }

  virtual Result handleConsoleCommand(const std::vector<String>& words, ConsoleStream *stream);

  void printCurrentSystemStatus(ConsoleStream *stream = NULL);


  enum WhichLED {
    LED_STATUS = 0,
    LED_COMM   = 1,
    LED_DRIVE  = 2
  };

  enum WhatColor {
    OFF    = 0,
    RED    = 1,
    GREEN  = 2,
    BLUE   = 3,
    YELLOW = 4,
    WHITE  = 5
  };
  Result setLED(WhichLED which, uint8_t r, uint8_t g, uint8_t b);
  Result setLED(WhichLED which, WhatColor color);
  void setLEDBrightness(uint8_t brightness);


protected:
  void registerParameters();
  void applyParameters();
  void stepRemoteInput();
  void driveButtonCB(float val, bool primary);
  void commTimeoutCB(Protocol* proto, float seconds);
  void estopCB();
  bool estopLatched();
  void dataFinishedCB(const NodeAddr& addr, uint8_t seqnum);
  void setControlParameters();
  float domeRollAngle();
  float domePitchAngle();
#if BB8_AUTOTUNE
  // Autotune (BB8Autotune.h), console "bb8 autotune": runs in velocity mode, without auto position; the remote's
  // drive and roll inputs are ignored meanwhile. Drive off, E-stop or a lost remote stop it.
  Result startAutotune(BB8Autotune::Phase phase, float speedShare, ConsoleStream* stream);
  void stopAutotune(const char* why, bool restoreMode = true);   // restoreMode false: the drive is being switched off
  void stepAutotune();          // in stepDriveMotor(), 50 Hz of the 100 Hz loop
  void applyAutotuneParams(const BB8Autotune::Params& a);
  BB8Autotune::Params autotuneParamsNow() const;
#endif

  float driveSpeedGoal_, bodyRollGoal_, domePitchGoal_, domeRollGoal_;
  float maxRollLoad_;
  bool pwmControl_;

  // Monaco over XBee (BBRemotes): the receiver writes the remote's inputs into the rem* values (-1..1; buttons
  // 0..1) and calls the callbacks, from protocol_.step()
#if BB8_RADIO_WIFI
  MUDPProtocol protocol_;
#else
  MXBProtocol protocol_;
#endif
  Receiver* receiver_;
  float remTurn_, remVel_, remP_, remR_, remH_, remHeadCtl_;
  bool commOK_;                   // a remote sent within the comm timeout
  bool driveBtnPressed_[2];       // primary / secondary drive button, for edge detection
  unsigned long msSinceDriveInput_;

  DriveMode driveMode_;

  bool runningStatus_;

  typedef enum {
    DOME_SERVO_NONE,
    DOME_SERVO_PITCH,
    DOME_SERVO_ROLL,
    DOME_SERVO_BOTH
  } DomeServoType;

  bb::IMU imu_;
  
  DomeServoType servoDomeToIMU_;
  unsigned int kioskDelay_;

  Mode mode_;

  bb::DCMotor driveMotor_, yawMotor_;
  bb::Encoder driveEncoder_;
  bb::IMUControlInput balanceInput_, rollInput_;
  bb::ServoControlOutput rollOutput_;
  bb::PIDController driveController_, balanceController_;
  BB8RollController rollController_;
  BB8PosCtrlInput posControlInput_;
  BB8PosCtrlOutput posControlOutput_;
  bb::PIDController autoPosController_, posController_; 
  float posControllerZero_;

  float remoteP_, remoteH_, remoteR_;
  float remotePSlewed_, remoteRSlewed_; // remote dome pitch/roll after the dome_remote_rate slew limit (servo degrees)
  float velGoal_, velRamped_, accelCmdFilt_; // speed setpoint from remote, ramped setpoint, low-passed commanded acceleration (m/s^2)
  float speedErr_;                           // ramped speed setpoint minus measured speed (mm/s), 0 with the drive off
  float annealP_, annealH_, annealR_, annealTime_;

  Adafruit_NeoPixel statusPixels_;
  bool commLEDOn_;


  bool servosOK_;
  // One motor ramp of the self test: ramps sign*PWM until the measure (encoder mm or gyro deg) reaches target.
  struct RampResult { float startPwm, endPwm, moved, peakMA; bool blocked; };
  RampResult rampMotor(bb::DCMotor& mot, float sign, bool yaw, float target);

#if BB8_AUTOTUNE
  BB8Autotune autotune_{bb8AutotuneLog, BODY_CIRCUMFERENCE / 6.2831853f, 307};   // dome shell CoM above the centre: the simulator's value
  bool autotuneActive_ = false;
  DriveMode autotuneSavedMode_ = DRIVE_OFF;
  uint8_t autotuneDiv_ = 0;
  BB8Autotune::Command autotuneCmd_{0, 0};
#else
  static const bool autotuneActive_ = false;
#endif
};


#endif // BB8_H