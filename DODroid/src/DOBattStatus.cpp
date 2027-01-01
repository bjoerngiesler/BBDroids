#include "DOBattStatus.h"
#include "DOConfig.h"
#include <Wire.h>

DOBattStatus DOBattStatus::batt;

// Voltage registers read directly: Adafruit's getBusVoltage_V() and getShuntVoltage_mV() multiply in double, which
// the SAMD21 can only do in software (and which links the double arithmetic). NaN if the read fails.
// INA219 set up as Adafruit's begin() did (setCalibration_32V_2A, now without the library): 32 V range, gain /8
// (320 mV), 12 bit, continuous; calibration 4096 = 0.1 mA per step of the current register.
static const uint16_t INA219_CONFIG = 0x399F, INA219_CALIBRATION = 4096;
static const float INA219_MA_PER_STEP = 0.1f;

static bool writeINA219Register(uint8_t addr, uint8_t reg, uint16_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(uint8_t(value >> 8));
  Wire.write(uint8_t(value & 0xff));
  return Wire.endTransmission() == 0;
}

static bool setupINA219(uint8_t addr) {
  return writeINA219Register(addr, 0x05, INA219_CALIBRATION) && writeINA219Register(addr, 0x00, INA219_CONFIG);
}

static float readINA219Register(uint8_t reg) {
  Wire.beginTransmission(BATT_STATUS_ADDR);
  Wire.write(reg);
  if(Wire.endTransmission() != 0) return NAN;
  if(Wire.requestFrom((int)BATT_STATUS_ADDR, 2) != 2) return NAN;
  uint16_t hi = Wire.read();
  uint16_t lo = Wire.read();
  return float(int16_t((hi << 8) | lo));
}

static float busVoltage() {   // register 2, bits 15..3, 4 mV per step
  float raw = readINA219Register(0x02);
  return isnan(raw) ? raw : float(uint16_t(int16_t(raw)) >> 3) * 0.004f;
}

// Register 4, signed. The calibration goes in again first: a sharp load can reset the chip, and without the
// calibration the current register reads 0 (Adafruit's getCurrent_mA() did the same).
static float current_mA() {
  if(!writeINA219Register(BATT_STATUS_ADDR, 0x05, INA219_CALIBRATION)) return NAN;
  float raw = readINA219Register(0x04);
  return isnan(raw) ? raw : raw * INA219_MA_PER_STEP;
}

#if defined(BATT_VOLTAGE_PRECISE)
static float shuntVoltage_mV() {   // register 1, signed, 10 uV per step
  float raw = readINA219Register(0x01);
  return isnan(raw) ? raw : raw * 0.01f;
}
#endif

DOBattStatus::DOBattStatus() {
  voltage_ = 0;
  current_ = 0;
  available_ = false;
}

bool DOBattStatus::begin() {
  // Check whether we exist
  int err;
  Wire.beginTransmission(BATT_STATUS_ADDR);
  err = Wire.endTransmission();
  if(err != 0) {
    bb::Console::console.printfBroadcast("Wire.endTransmission() returns error %d while detecting battery monitor at 0x%x\n", err, BATT_STATUS_ADDR);
    available_ = false;
    return false;
  }

  if(!setupINA219(BATT_STATUS_ADDR)) {
    available_ = false;
    return false;
  }
  available_ = true;
  return true;
}
  
bool DOBattStatus::available() {
  return available_;
}

bool DOBattStatus::updateVoltage() {
  if(!available_) return false;

#if defined(BATT_VOLTAGE_PRECISE)
  voltage_ = shuntVoltage_mV() / 1000 + busVoltage();
#else 
  voltage_ = busVoltage();
#endif


  if(isnan(voltage_) || !isfinite(voltage_)) {
    available_ = false;
    voltage_ = -1;
    return false;
  }
  return true;
}

bool DOBattStatus::updateCurrent() {
  if(!available_) return false;
  current_ = current_mA();
  if(isnan(current_) || !isfinite(current_)) {
    available_ = false;
    current_ = -1;
    return false;
  }
  return true;
}

float DOBattStatus::current() {
  return current_;
}

float DOBattStatus::voltage() {
  return voltage_;
}

bb::BatteryState DOBattStatus::getBatteryState() {
  bb::BatteryState batteryState;
  if(!available_) {
    batteryState.errorState = bb::ERROR_NOT_PRESENT;
    return batteryState;
  }

  batteryState.errorState = bb::ERROR_OK;
  batteryState.voltage = voltage_;
  batteryState.current = current_;
  return batteryState;
}

