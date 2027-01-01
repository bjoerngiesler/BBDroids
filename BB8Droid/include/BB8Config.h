#if !defined(BB8CONFIG_H)
#define BB8CONFIG_H

#include <Arduino.h>
#include <math.h>
#include <LibBB.h>

static const bb::DroidType DROID_TYPE = bb::DroidType::DROID_BB8;
static const char*         DROID_NAME = "Generic BB-8";
static const uint8_t       BUILDER_ID = 0; // Reserved values: 0 - Bjoern, 1 - Felix, 2 - Micke, 3 - Brad
static const uint8_t       DROID_ID = 0;

static const float BODY_CIRCUMFERENCE             = 2*M_PI*253.0;
static const float DRIVE_MOTOR_TICKS_PER_TURN     = 4776.384;

// Self test of the motors (BB8::motorTest()): PWM ramps from MIN up, one step per 10 ms, until the drive encoder has
// moved ST_DRIVE_DISTANCE mm or the gyro has seen ST_YAW_ANGLE degrees of yaw, then the same back. Skipped below
// ST_MOTOR_MIN_VOLTAGE on battery 1 (USB alone powers the board, not the motors).
static const float ST_MOTOR_MIN_PWM     = 20;
static const float ST_MOTOR_MAX_PWM     = 220;
static const float ST_DRIVE_DISTANCE    = 30;    // mm
static const float ST_YAW_ANGLE         = 5;     // deg
static const float ST_ABORT_MILLIAMPS   = 3000;  // above the current at rest: stop the ramp
static const float ST_MOTOR_MIN_VOLTAGE = 6.0;
static const float DRIVE_MOTOR_MAX_SPEED_MM_PER_S = 2000.0;
static const float DOME_ROLL_REDUCTION            = 2.0;  // dome roll servo degrees per degree of dome motion around sphere center
static const float DOME_PITCH_REDUCTION           = 2.0;  // dome pitch servo degrees per degree of dome motion around sphere center (2:1 Bowden, like roll)
static const float ROLL_RATE_FILTER_CUTOFF        = 15.0; // Hz, low-pass on gyro roll rate used for damping

struct BB8Params {
  // Motion Limits
  float bodyRollRange     = 23.0; // pendulum degrees (23: contact at about +-26 with the 1:1 linkage, 2026-12-31) (servo degrees = range * body_roll_ratio). In the station don't go beyond 25, in the droid 30 is OK
  float bodyRollCurMax    = 2200; // mA, body_roll_cur_max: roll servo runs in current-limited position mode and gives way above this
  float rollTempStart     = 60;   // deg C, roll_temp_start: above this servo temperature body_roll_cur_max is reduced linearly...
  float rollTempEnd       = 75;   // deg C, roll_temp_end: ...down to roll_cur_hot at this temperature (servo shuts down at 80)
  float rollCurHot        = 500;  // mA, roll_cur_hot
  float bodyRollSrvKp     = 1600; // body_roll_srv_kp: the roll servo's own position P gain (XM430 default 800; 1600 chosen 2026-12-31, 1800+ wiggles)
  float bodyRollSrvKi     = 0;    // body_roll_srv_ki: its position I gain (default 0)
                                  // (XM430-W350 stall ~2300 mA at 12 V); overload shutdown off, overheating shutdown on. 0 = plain position mode.
  float rollRangeSpeed    = 800;  // mm/s, roll_range_speed: above this measured speed the pendulum range and the stick's lean goal
                                  // shrink by roll_range_speed/|speed|, so fast curves don't hold the servo near stall (sim 2026-12-31). 0 = off.
  float bodyRollReduction = 1.0;  // body_roll_ratio: servo degrees per degree of pendulum tilt (was the constant ROLL_REDUCTION). Linkage was 2:1 on 2026-12-31, changed to ~1:1 the same day
  float bodyRollOffset    = 0;
  float bodyRollVel       = 500;
  float bodyRollAccel     = 60;    // was 30. 60 together with rollKdSpeed keeps the roll loop stable when cornering at speed (sim/README.md, 3.7)
  float domePitchRange    = 45.0;
  float domePitchOffset   = 0.0;
  float domePitchVel      = 100;
  float domeHeadingRange  = 90.0;
  float domeHeadingOffset = 0.0;
  float domeHeadingVel    = 100;
  float domeRollRange     = 20.0;
  float domeRollOffset    = 0.0;
  float domeRollVel       = 100;
 
  // PID controller parameters
  float driveSpeedKp       = 0.05f;
  float driveSpeedKi       = 0.2f;
  float driveSpeedKd       = 0.0f;

  float balKp              = 25;
  float balKi              = 0;
  float balKd              = 0.2;

  // Roll controller, all in body degrees (gear reduction applied at the output):
  // tilt = rollKff*goal + rollKp*err + rollKi*int(err) - rollKd*gyroRate
  // Note: old rollKp=2 was in servo degrees, equivalent to ~0.55 here.
  // Tuned in simulation for a roll reduction of 1 (gains are per pendulum degree, so body_roll_reduction keeps them valid), body_roll_accel=30, pendulum 4.5kg@155mm, head ~1kg (see sim/README.md).
  float rollKp             = 0.5;
  float rollKi             = 0.4;
  float rollKd             = 0.4;  // deg tilt per deg/s of measured roll rate
  float rollKdSpeed        = 1000; // mm/s, above this measured speed rollKd is scaled by rollKdSpeed/|speed| (0 = off)
  float rollKff            = 0.5;  // feedforward from the roll goal (1.0 = same open-loop lean as roll_direct). 0.5 turns in
                                   // about 5x faster (sim/README.md, section 6.6); was 0. Tune on hardware.

  // Auto position control (DRIVE_AUTO_POS), (mm/s speed setpoint) per mm of encoder position. Tuned in the simulation
  // (sim/README.md, section 6.7): stops within ~12 mm after releasing the stick, holds on slopes. Was 0 (no hold).
  float autoPosKp          = 3;
  float autoPosKi          = 0.5;
  float autoPosKd          = 0;
  float autoPosMaxSpeed    = 50;   // mm/s, switch to auto position only below this measured speed (0 = no condition) ...
  float autoPosMaxWait     = 1.0;  // s, ... or at the latest this long after the 500 ms no-input delay

  float posKp             = 1.2;
  float posKi             = 0.2;
  float posKd             = 0;

  // Flags to modify roll behavior
  bool rollDirect          = false;
  bool rollInhibit         = true;  // off until the roll tests on the stand are done (user, 2026-12-31)
  bool rollDebug           = false;
  bool autoPosControl      = false;

  float driveSpeedDeadband = 0.01f;
  float driveAccelMax      = 3000;   // mm/s^2 ramp on the speed setpoint from the remote (0 = off). Also defines the commanded acceleration for the dome feedforward.
                                     // Was 1200 while the dome pitch range was wrongly halved (the head hit its stop and nodded back); with the range fixed,
                                     // 3000 nods back ~7 deg at full stick, dome load about the same (sim/README.md, 6.5).
  float driveDecelMax      = 3000;   // mm/s^2 ramp while braking (0 = same as driveAccelMax). With 1200 for braking too, the droid stopped
                                     // about 30% later than the Cary Christie V1 drive; 3000 stops shorter than Cary at similar dome shear (sim/README.md, 6.5).
  float driveSpeedIMax     = 255;    // Max I share of the drive speed controller in PWM: errI is bounded to +-driveSpeedIMax/(driveSpeedKi*encoder controlGain) (was a fixed errI bound of 255 = ~153 PWM incl. controlGain).
  float driveSpeedMax      = DRIVE_MOTOR_MAX_SPEED_MM_PER_S;
  float rollAngleMax       = 20.0;

  float rollIMax            = 50;
  // Faster return to upright: when the roll goal moves towards zero, bleed the I state towards the share
  // that belongs to the new goal with this time constant. Only active for rollReturnWindow seconds after
  // the stick moved towards center, so steady disturbances are still integrated away. 0 = off.
  float rollIBleedTau       = 0.4;   // s
  float rollReturnWindow    = 1.5;   // s
  // Optional input shaper on the roll goal (0 = off, 1 = ZV, 2 = ZVD), tuned to the rocking period.
  int   rollShaper          = 0;
  float rollShaperT         = 2.3;   // s, max 4 s at 100 Hz
  float rollTorquePercent   = 90;

  bool domeHeadingServoReverse = true;
  bool domeRollServoReverse    = true;
  bool domePitchServoReverse   = false;
  bool bodyRollServoReverse    = true;   // 2026-12-31: with the current linkage servo + gives roll - unless reversed

  float faDomeAnnealTime     = .5;     // Time it takes for all head axes ot return to 0 after control has been relinquished.
  float faDomeAnnealDelay    = .3;     // Delay before we anneal the head position if button is released
  float domeRemoteRate       = 60;     // deg/s around the sphere center: slew limit on the remote dome pitch/roll command (0 = off).
                                       // Limits dome shear from fast head stick moves, e.g. a full swing at speed (sim/README.md, 6.6).
  // Head compensation and feedforward: the "ideal" set from the simulation (sim/README.md, section 5/6), for
  // pendulum 4.5 kg @ 155 mm and the MEASURED head of 0.75 kg @ 295 mm. Signs are in the simulation's convention
  // and NOT verified on hardware - check them first (sim/README.md, section 8) and recompute if the head changes.
  float faSpeedSPToDome      = .01;    // Dome pitch (servo deg) per mm/s of speed setpoint. Keeps the head upright at constant speed. Was -.01.
  float faRollSPToDome       = -.5;
  float faDomePitchToWeight  = -.46;   // Balance setpoint shift (deg pendulum pitch) per deg of measured dome pitch around sphere center.
                                       // Ideal -(m_head*L)/(m_weight*l - m_head*L). Was .5 but unused.
  float faAccelToDome        = 15;     // Dome pitch (deg around sphere center) per m/s^2 of commanded acceleration (pure feedforward, no IMU).
  float domeAccelTau         = 0.5;    // s, low-pass on commanded acceleration for faAccelToDome
  float faDomeSPAccel        = 0;      // Dome pitch (servo deg) per mm/s of speed error (ramped setpoint - measured speed), like D-O's faNeckSPAccel.
                                       // Uses the encoder, so it is feedback. 0 = off; sign in sim convention not verified (sim/README.md, 6.4).
  bool  domeCompRemoteOnly   = true;   // faDomePitchToWeight acts only on the remote share of the dome pitch, not on the automatic feedforward
  float faDomeRollToWeight   = -.32;   // Counterweight tilt per deg of measured dome roll, both around sphere center. Ideal -(m_head*L)/(m_weight*l). Was 0.
};

static const int DOME_HEADING_SERVO  = 1;
static const int DOME_ROLL_SERVO     = 2;
static const int DOME_PITCH_SERVO    = 3;
static const int BODY_ROLL_SERVO     = 4;

static const uint8_t SOUND_FOLDER_SYSTEM  = 99;
static const uint8_t SOUND_STARTING_UP    = 1;
static const uint8_t SOUND_XBEE_OK        = 2;
static const uint8_t SOUND_XBEE_FAILURE   = 3;
static const uint8_t SOUND_WIFI_OK        = 4;
static const uint8_t SOUND_WIFI_FAILURE   = 5;
static const uint8_t SOUND_SERVOS_OK      = 6;
static const uint8_t SOUND_SERVOS_FAILURE = 7;
static const uint8_t SOUND_BB8_OK         = 8;
static const uint8_t SOUND_BB8_FAILURE    = 9;
static const uint8_t SOUND_MAINLOOP       = 255;

//#define BATT_VOLTAGE_PRECISE // if #defined, this causes BB8BattStatus::updateVoltage() compute the correct voltage from the bus and across the shunt, but it takes twice the time.

//#define SERIALTX_MODE_SPEKTRUM
#define SERIALTX_MODE_XBEE

// Left side pins
static const uint8_t P_YAW_EN          = 15; // A0
static const uint8_t P_YAW_A           = 16; // A1
static const uint8_t P_YAW_B           = 17; // A2
static const uint8_t P_YAW_PWM         = 18; // A3
static const uint8_t P_DRIVE_PWM       = 19; // A4
static const uint8_t P_DRIVE_EN        = 20; // A5
static const uint8_t P_DYNAMIXEL_RTS   = 21; // A6
static const uint8_t P_SERIALTX_TX     = 0;  // OK
static const uint8_t P_SERIALTX_RX     = 1;  // OK
static const uint8_t P_DRIVE_A         = 2;
static const uint8_t P_DRIVE_B         = 3;
static const uint8_t P_STATUS_NEOPIXEL = 4;
static const uint8_t P_BALL1_NEOPIXEL  = 5;

// Right side pins
static const uint8_t P_DRIVEENC_B      = 6;   // OK
static const uint8_t P_DRIVEENC_A      = 7;   // OK
static const uint8_t P_DFPLAYER_TX     = 8;   // OK
static const uint8_t P_DFPLAYER_RX     = 9;   // OK
static const uint8_t P_BALL2_NEOPIXEL  = 10;
static const uint8_t P_I2C_SDA         = 11;  // OK
static const uint8_t P_I2C_SCL         = 12;  // OK
static const uint8_t P_DYNAMIXEL_RX    = 13;
static const uint8_t P_DYNAMIXEL_TX    = 14;

static const uint8_t BATT1_STATUS_ADDR   = 0x40;
static const uint8_t BATT2_STATUS_ADDR   = 0x41;

static const uint8_t BALL1_NEOPIXEL_COUNT = 10;
static const uint8_t BALL2_NEOPIXEL_COUNT = 10;

// I2C Peripherals
static const uint8_t IMU_ADDR           = 0x6a;


#endif // BB8CONFIG_H
