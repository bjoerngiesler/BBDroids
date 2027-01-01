#include "BB8BattStatus.h"
#include "BB8Config.h"
#include <Wire.h>

BB8BattStatus BB8BattStatus::batt;

static const uint8_t inaAddrs[2] = {BATT1_STATUS_ADDR, BATT2_STATUS_ADDR};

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

static float readINA219Register(uint8_t addr, uint8_t reg) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if(Wire.endTransmission() != 0) return NAN;
  if(Wire.requestFrom((int)addr, 2) != 2) return NAN;
  uint16_t hi = Wire.read();
  uint16_t lo = Wire.read();
  return float(int16_t((hi << 8) | lo));
}

static float busVoltage(uint8_t addr) {   // register 2, bits 15..3, 4 mV per step
  float raw = readINA219Register(addr, 0x02);
  return isnan(raw) ? raw : float(uint16_t(int16_t(raw)) >> 3) * 0.004f;
}

// Register 4, signed. The calibration goes in again first: a sharp load can reset the chip, and without the
// calibration the current register reads 0 (Adafruit's getCurrent_mA() did the same).
static float current_mA(uint8_t addr) {
  if(!writeINA219Register(addr, 0x05, INA219_CALIBRATION)) return NAN;
  float raw = readINA219Register(addr, 0x04);
  return isnan(raw) ? raw : raw * INA219_MA_PER_STEP;
}

#if defined(BATT_VOLTAGE_PRECISE)
static float shuntVoltage_mV(uint8_t addr) {   // register 1, signed, 10 uV per step
  float raw = readINA219Register(addr, 0x01);
  return isnan(raw) ? raw : raw * 0.01f;
}
#endif

BB8BattStatus::BB8BattStatus() {
  for(int i=BATT_1; i<=BATT_2; i++) {
    status_[i].voltage = 0;
    status_[i].current = 0;
    status_[i].available = false;
  }
}

bool BB8BattStatus::begin() {
  for(int i=BATT_1; i<=BATT_2; i++) status_[i].available = setupINA219(inaAddrs[i]);
  return true;
}
  
bool BB8BattStatus::available(BB8BattStatus::Battery batt) {
  if(batt == BATT_BOTH) return available(BATT_1) && available(BATT_2);
  else return status_[batt].available;
}

bool BB8BattStatus::updateVoltage(BB8BattStatus::Battery batt) {
  if(!available(batt)) return false;
  if(batt == BATT_BOTH) return updateVoltage(BATT_1) && updateVoltage(BATT_2);
  else {
#if defined(BATT_VOLTAGE_PRECISE)
    float voltage = shuntVoltage_mV(inaAddrs[batt]) / 1000 + busVoltage(inaAddrs[batt]);
#else 
    float voltage = busVoltage(inaAddrs[batt]);
#endif
    if(isnan(voltage) || !isfinite(voltage)) {
      status_[batt].available = false;
      status_[batt].voltage = -1;
    } else {
      status_[batt].voltage = voltage;
    }
  }
  return true;
}

bool BB8BattStatus::updateCurrent(BB8BattStatus::Battery batt) {
  if(!available(batt)) return false;
  if(batt == BATT_BOTH) return updateCurrent(BATT_1) && updateCurrent(BATT_2);
  else {
    float current = current_mA(inaAddrs[batt]);
    if(isnan(current) || !isfinite(current)) {
        status_[batt].available = false;
        status_[batt].current = -1;
    } else {
      status_[batt].current = current;
    }
  }
  return true;
}

float BB8BattStatus::current(BB8BattStatus::Battery batt) {
  if(batt == BATT_BOTH) return status_[BATT_1].current + status_[BATT_2].current;
  return status_[batt].current;
}

float BB8BattStatus::voltage(BB8BattStatus::Battery batt) {
  if(batt == BATT_BOTH) return min(status_[BATT_1].voltage, status_[BATT_2].voltage);
  return status_[batt].voltage;
}

bb::BatteryState BB8BattStatus::getBatteryState(BB8BattStatus::Battery batt) {
  bb::BatteryState batteryState;
  if(!available(batt)) {
    batteryState.errorState = bb::ERROR_NOT_PRESENT;
    return batteryState;
  }

  batteryState.errorState = bb::ERROR_OK;
  batteryState.voltage = voltage(batt);
  batteryState.current = current(batt);;
  return batteryState;
}
