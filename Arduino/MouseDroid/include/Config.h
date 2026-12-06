#if !defined(CONFIG_H)
#define CONFIG_H

#include <sys/types.h>
#include <Arduino.h>

// Sound player (DFPlayer Mini) on Serial1
static const uint8_t RX_PIN = D7;
static const uint8_t TX_PIN = D6;
// Servos. CHECK these against your wiring: steering servo, and the drive servo / ESC.
static const uint8_t STEER_SERVO_PIN = D10;
static const uint8_t DRIVE_SERVO_PIN = D9;

#endif // CONFIG_H
