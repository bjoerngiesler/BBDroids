// c++ -std=c++17 -I../include test_clocksync.cpp -o /tmp/t && /tmp/t
#include "ClockSync.h"
#include <cstdio>
#include <random>
#include <cmath>

int main() {
  std::mt19937 rng(1);
  std::uniform_real_distribution<double> delay(30, 2000);       // us: I2C + slave task latency, jittered
  int fails = 0;
  // first run: the droid has been up for 2 hours (past micros()' 32-bit wrap); local clock runs 30 ppm fast
  for(int restart = 0; restart < 2; restart++) {
    ClockSync cs;
    double droidStart = restart ? 100e6 : 7200e6;               // second run: then a droid restart
    double maxErr = 0;
    for(int k = 0; k < 600; k++) {                               // 60 s at 10 Hz
      double tDroid = droidStart + k * 100000.0;                 // true droid time (us, 64 bit)
      double tLocal = 5e6 + (tDroid - droidStart) * (1 + 30e-6); // local clock
      cs.received((uint64_t)tDroid, (int64_t)(tLocal + delay(rng)));
      if(k > 10) {
        int64_t est;
        double qLocal = tLocal + 20000;                          // an image 20 ms later
        if(!cs.toDroid((int64_t)qLocal, (int64_t)qLocal, est)) { printf("not synced at %d\n", k); fails++; continue; }
        double truth = tDroid + 20000 / (1 + 30e-6);
        maxErr = fmax(maxErr, fabs(est - truth));
      }
    }
    printf("run %d: max error %.0f us over 60 s (droid up %.0f s)\n", restart, maxErr, droidStart / 1e6);
    if(maxErr > 1000) fails++;
    if(restart) {                                                // droid reboots: micros() starts again
      for(int k = 0; k < 5; k++) cs.received(1000 + k * 100000, (int64_t)(70e6 + k * 100000 + 50));
      int64_t est;
      bool ok = cs.toDroid((int64_t)(70e6 + 400000 + 10000), (int64_t)(70e6 + 450000), est);
      printf("after droid restart: resets %u, synced %d, error %.0f us\n", cs.resets, ok, ok ? fabs(est - (1000 + 400000 + 10000 - 50)) : -1.0);
      if(cs.resets != 1 || !ok || fabs(est - (1000 + 400000 + 10000 - 50)) > 100) fails++;
      ok = cs.toDroid(80e6, 80e6, est);
      printf("10 s without messages: synced %d\n", ok);
      if(ok) fails++;
    }
  }
  printf(fails ? "FAILED\n" : "PASSED\n");
  return fails != 0;
}
