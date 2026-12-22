#include "DOHeadingControl.h"

#include <math.h>

static float clampTo(float v, float limit) {
  if(v > limit) return limit;
  if(v < -limit) return -limit;
  return v;
}

void DOHeadingControl::update(float gyroRate, float pitch, float roll, float leftMM, float rightMM, float dt) {
  // The gyro turns with the body; leaning, it measures less than the rate about the vertical.
  float c = cosf(pitch / R2D) * cosf(roll / R2D);
  if(c < 0.5f) c = 0.5f;
  float rate = (gyroRate - bias_) / c;
  if(first_) {
    first_ = false;
    lastRate_ = rate;
    winLeft_ = leftMM; winRight_ = rightMM;
  }
  float turn = 0.5f * (rate + lastRate_) * dt;
  lastRate_ = rate;
  heading_ += turn;

  winTime_ += dt;
  winTurn_ += turn;
  if(winTime_ < WINDOW) return;
  float dl = leftMM - winLeft_, dr = rightMM - winRight_;
  if(fabsf(dl) < STILL_MM && fabsf(dr) < STILL_MM) {
    float residual = (winTurn_ - (dr - dl) / trackMM_ * R2D) / winTime_;
    if(fabsf(residual) < MAX_RESIDUAL) bias_ = clampTo(bias_ + BIAS_GAIN * residual, MAX_BIAS);
  }
  winTime_ = winTurn_ = 0;
  winLeft_ = leftMM; winRight_ = rightMM;
}

float DOHeadingControl::control(float vel, float rot, float dt) {
  float rate = rateCommand(rot);
  if(fabsf(vel) < MIN_VEL && fabsf(rate) < 1.0f) {
    reset();
    return rot;
  }

  target_ += rate * dt;
  err_ = clampTo(target_ - heading_, fabsf(rate) > 1.0f ? MAX_ERR_TURNING : MAX_ERR_HOLDING);
  target_ = heading_ + err_;

  float e = 0;
  if(err_ > ERR_DEADBAND) e = err_ - ERR_DEADBAND;
  else if(err_ < -ERR_DEADBAND) e = err_ + ERR_DEADBAND;
  float correction = kp_ * e + kd_ * (rate - lastRate_);      // deg/s
  return rot - clampTo(correction / R2D * trackMM_ / 2.0f, MAX_CORRECTION);
}
