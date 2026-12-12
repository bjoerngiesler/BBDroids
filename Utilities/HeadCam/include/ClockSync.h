// The droid's clock on this board: offset by the minimum delay over a window of sync messages.
// Plain C++ (no Arduino), so it can be tested on a computer (test/test_clocksync.cpp). Not thread-safe: the
// caller locks.
#if !defined(CLOCKSYNC_H)
#define CLOCKSYNC_H

#include <stdint.h>

class ClockSync {
public:
  static const int SAMPLES = 50;                 // at 10 Hz: the minimum over the last 5 s
  static const int64_t TIMEOUT_US = 2000000;     // no message for 2 s: not synchronised

  // A message with the droid's time since boot (us, 64 bit), received at localUs (this board's clock, us)
  void received(uint64_t droidUs, int64_t localUs) {
    int64_t delta = (int64_t)droidUs - last_;
    if(count_ == 0 || delta < 0 || delta > 60000000) {   // first message, droid restarted, or a long gap
      if(count_ != 0) resets++;
      count_ = 0;
      pos_ = 0;
    }
    last_ = (int64_t)droidUs;
    offsets_[pos_] = localUs - (int64_t)droidUs;
    pos_ = (pos_ + 1) % SAMPLES;
    if(count_ < SAMPLES) count_++;
    lastLocalUs_ = localUs;
    messages++;
  }

  bool synced(int64_t nowUs) const { return count_ >= 3 && nowUs - lastLocalUs_ < TIMEOUT_US; }

  // The droid's time (us, = micros() extended to 64 bit) for a local time, if synchronised at nowUs
  bool toDroid(int64_t localUs, int64_t nowUs, int64_t& droidUs) const {
    if(!synced(nowUs)) return false;
    int64_t off = offsets_[0];
    for(int i = 1; i < count_; i++) if(offsets_[i] < off) off = offsets_[i];
    droidUs = localUs - off;
    return true;
  }

  int windowCount() const { return count_; }
  int64_t lastLocalUs() const { return lastLocalUs_; }
  uint32_t messages = 0, resets = 0;

private:
  int64_t offsets_[SAMPLES] = {};
  int count_ = 0, pos_ = 0;
  int64_t lastLocalUs_ = 0;
  int64_t last_ = 0;
};

#endif // CLOCKSYNC_H
