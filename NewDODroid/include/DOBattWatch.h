#if !defined(DOBATTWATCH_H)
#define DOBATTWATCH_H

//! Decides from the battery voltage whether to warn and whether to lock the droid (drive and head off until a
//! restart, to protect the LiPos). Short dips under load do neither: the voltage has to stay low for HOLD_MS.
class DOBattWatch {
public:
  static constexpr unsigned long HOLD_MS = 1000;
  static constexpr float NO_BATTERY = 2.0f;     // below this there is no battery, only USB
  static constexpr float WARN_HYSTERESIS = 0.2f;

  DOBattWatch(float lockBelow, float warnBelow): lockBelow_(lockBelow), warnBelow_(warnBelow) {}

  //! Call a few times per second with a fresh reading. Returns true once, when the lock engages.
  bool update(float volts, unsigned long ms) {
    if(!(volts > NO_BATTERY)) {                 // also NaN
      belowLock_ = belowWarn_ = warning_ = false;
      return false;
    }

    if(volts >= warnBelow_) belowWarn_ = false;
    else if(!belowWarn_) { belowWarn_ = true; warnSince_ = ms; }
    if(belowWarn_ && ms - warnSince_ >= HOLD_MS) warning_ = true;
    if(volts >= warnBelow_ + WARN_HYSTERESIS) warning_ = false;

    if(volts >= lockBelow_) belowLock_ = false;
    else if(!belowLock_) { belowLock_ = true; lockSince_ = ms; }
    if(locked_ || !belowLock_ || ms - lockSince_ < HOLD_MS) return false;
    locked_ = true;
    return true;
  }

  bool warning() const { return warning_; }
  bool locked() const { return locked_; }       // stays, also when the voltage recovers without load
  void reset() { belowLock_ = belowWarn_ = warning_ = locked_ = false; }

protected:
  float lockBelow_, warnBelow_;
  bool belowLock_ = false, belowWarn_ = false, warning_ = false, locked_ = false;
  unsigned long lockSince_ = 0, warnSince_ = 0;
};

#endif
