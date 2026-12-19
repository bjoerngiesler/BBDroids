#if !defined(BB8_H)
#define BB8_H

#include <LibBB.h>
#include <LibBBRemotes.h>
#include <Adafruit_NeoPixel.h>

#include "BB8Config.h"
#include "BB8Controllers.h"

using namespace bb;
using namespace bb::rmt;

class BB8: public Subsystem {
public:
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

  virtual void printExtendedStatus(ConsoleStream *stream = NULL);

    enum DriveMode {
    DRIVE_OFF      = 0,
    DRIVE_VEL      = 1,
    DRIVE_POS      = 2,
    DRIVE_AUTO_POS = 3
  };

  void switchDrive(DriveMode mode);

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
  void setServoParameters();
  float domeRollAngle();
  float domePitchAngle();

  float driveSpeedGoal_, bodyRollGoal_, domePitchGoal_, domeRollGoal_;
  float maxRollLoad_;
  bool pwmControl_;

  // Monaco over XBee (BBRemotes): the receiver writes the remote's inputs into the rem* values (-1..1; buttons
  // 0..1) and calls the callbacks, from protocol_.step()
  MXBProtocol protocol_;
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
};


#endif // BB8_H