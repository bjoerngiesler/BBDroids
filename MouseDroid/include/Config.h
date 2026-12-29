#if !defined(CONFIG_H)
#define CONFIG_H

#include <sys/types.h>
#include <Arduino.h>

// Sound player (DFPlayer Mini) on Serial1: the ESP32 receives on D1 (DFPlayer's TX), sends on D0 (DFPlayer's RX)
static const uint8_t RX_PIN = D1;
static const uint8_t TX_PIN = D0;
// Servos. CHECK these against your wiring: steering servo, and the drive servo / ESC.
static const uint8_t STEER_SERVO_PIN = D10;
static const uint8_t DRIVE_SERVO_PIN = D9;
// Lights: the board's own LED, LOW = on
static const uint8_t LED_PIN = 21;

#endif // CONFIG_H
