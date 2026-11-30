#include "IncTranslation.h"
#include <math.h>

static const float DEG2RAD = 0.017453292519943f;

float IncTranslation::Vec3::norm() const { return sqrtf(x*x + y*y + z*z); }

IncTranslation::Mat3 IncTranslation::Mat3::operator*(const Mat3& o) const {
    Mat3 r;
    for(int i=0; i<3; i++) for(int j=0; j<3; j++)
        r.m[i][j] = m[i][0]*o.m[0][j] + m[i][1]*o.m[1][j] + m[i][2]*o.m[2][j];
    return r;
}

IncTranslation::Mat3 IncTranslation::expMap(const Vec3& w) {
    Mat3 r;
    float th = w.norm();
    if(th < 1e-9f) return r;
    float kx = w.x/th, ky = w.y/th, kz = w.z/th;
    float c = cosf(th), s = sinf(th), C = 1 - c;
    r.m[0][0] = c + kx*kx*C;    r.m[0][1] = kx*ky*C - kz*s; r.m[0][2] = kx*kz*C + ky*s;
    r.m[1][0] = ky*kx*C + kz*s; r.m[1][1] = c + ky*ky*C;    r.m[1][2] = ky*kz*C - kx*s;
    r.m[2][0] = kz*kx*C - ky*s; r.m[2][1] = kz*ky*C + kx*s; r.m[2][2] = c + kz*kz*C;
    return r;
}

IncTranslation::Vec3 IncTranslation::clamp(const Vec3& v) const {
    auto c = [this](float f) { return f > limit_ ? limit_ : (f < -limit_ ? -limit_ : f); };
    return Vec3(c(v.x), c(v.y), c(v.z));
}

void IncTranslation::addSample(const Vec3& acc, const Vec3& gyro, float dt) {
    if(!active_) {
        // Only rest data is useful for the calibration; while a gesture runs, the buffer is frozen.
        accBuf_[bufPos_] = acc;
        gyroBuf_[bufPos_] = gyro;
        dtBuf_[bufPos_] = dt;
        bufPos_ = (bufPos_ + 1) % BUFFER_LEN;
        if(bufCount_ < BUFFER_LEN) bufCount_++;
        if(dt > 0 && dt < 0.1f) sinceRestBiasS_ += dt;
        trackRest();
        return;
    }
    integrate(acc, gyro, dt);
}

// Real rest (on the table, or held very steadily): the mean gyro rate is the bias. Checked on the newest
// STILL_SAMPLES; the bias follows slowly, so a single slightly-moving window doesn't spoil it.
void IncTranslation::trackRest() {
    if(bufCount_ < STILL_SAMPLES) return;
    Vec3 ma, mg;
    for(int i=0; i<STILL_SAMPLES; i++) { ma = ma + accBuf_[bufIndex(i)]; mg = mg + gyroBuf_[bufIndex(i)]; }
    ma = ma * (1.0f / STILL_SAMPLES);
    mg = mg * (1.0f / STILL_SAMPLES);
    for(int i=0; i<STILL_SAMPLES; i++) {
        if((accBuf_[bufIndex(i)] - ma).norm() > stillAccelDev) return;
        if((gyroBuf_[bufIndex(i)] - mg).norm() > stillGyroDev) return;
    }
    restBias_ = haveRestBias_ ? restBias_ * 0.9f + mg * 0.1f : mg;
    haveRestBias_ = true;
    sinceRestBiasS_ = 0;
}

void IncTranslation::integrate(const Vec3& acc, const Vec3& gyro, float dt) {
    if(dt <= 0 || dt > 0.1f) return;   // a stall: skip rather than integrate a huge step

    Vec3 w = (gyro - gyroBias_) * DEG2RAD;
    R_ = R_ * expMap(w * dt);
    Vec3 a = (R_ * acc - gRef_) * G;   // motion acceleration in the press frame, m/s^2

    t_ += dt;
    tSinceZupt_ += dt;
    if(a.norm() < zuptAccel && w.norm() < zuptGyro * DEG2RAD) stillCount_++;
    else stillCount_ = 0;

    if(stillCount_ >= zuptSamples) {
        if(stillCount_ == zuptSamples) stats_.zuptCount++;
        v_ = Vec3();
        tSinceZupt_ = 0;
    } else {
        p_ = p_ + v_ * dt + a * (0.5f * dt * dt);
        v_ = v_ + a * dt;
    }
}

void IncTranslation::begin(float headingDeg) {
    stats_ = GestureStats();
    // Calibration window: the buffer without its newest JOLT_SAMPLES (the button press shakes the remote).
    int jolt = bufCount_ > JOLT_SAMPLES ? JOLT_SAMPLES : 0;
    int nCal = bufCount_ - jolt;
    Vec3 winGyro;
    if(nCal >= MIN_CALIB_SAMPLES) {
        gRef_ = Vec3();
        for(int i=jolt; i<bufCount_; i++) { gRef_ = gRef_ + accBuf_[bufIndex(i)]; winGyro = winGyro + gyroBuf_[bufIndex(i)]; }
        gRef_ = gRef_ * (1.0f / nCal);
        winGyro = winGyro * (1.0f / nCal);
        for(int i=jolt; i<bufCount_; i++) {
            float da = (accBuf_[bufIndex(i)] - gRef_).norm(), dg = (gyroBuf_[bufIndex(i)] - winGyro).norm();
            if(da > stats_.restAccelDevG) stats_.restAccelDevG = da;
            if(dg > stats_.restGyroDevDps) stats_.restGyroDevDps = dg;
        }
        stats_.restOK = nCal >= STILL_SAMPLES / 2 && stats_.restAccelDevG < restAccelDev && stats_.restGyroDevDps < restGyroDev;
    } else if(gRef_.norm() < 0.5f) {
        gRef_ = Vec3(0, 0, 1);   // never calibrated: assume flat
        jolt = 0;
    } else {
        jolt = 0;                // pressed again right after a gesture: keep the previous calibration
    }
    if(haveRestBias_) { gyroBias_ = restBias_; stats_.restBias = true; stats_.restBiasAgeS = sinceRestBiasS_; }
    else if(nCal >= MIN_CALIB_SAMPLES) gyroBias_ = winGyro;

    // World frame from the press frame: up from g_ref; the body x axis, made horizontal, points along the
    // heading, so world x is that direction turned back by the heading.
    Vec3 up = gRef_ * (1.0f / (gRef_.norm() > 1e-6f ? gRef_.norm() : 1.0f));
    Vec3 bx(1, 0, 0);
    if(fabsf(up.x) > 0.9f) bx = Vec3(0, 1, 0);    // body x almost vertical: use body y as the reference
    Vec3 fwd = bx - up * bx.dot(up);
    fwd = fwd * (1.0f / fwd.norm());
    Vec3 left = up.cross(fwd);
    float c = cosf(headingDeg * DEG2RAD), s = sinf(headingDeg * DEG2RAD);
    Vec3 wx = fwd * c - left * s, wy = fwd * s + left * c;
    world_.m[0][0] = wx.x; world_.m[0][1] = wx.y; world_.m[0][2] = wx.z;
    world_.m[1][0] = wy.x; world_.m[1][1] = wy.y; world_.m[1][2] = wy.z;
    world_.m[2][0] = up.x; world_.m[2][1] = up.y; world_.m[2][2] = up.z;

    R_ = Mat3();
    v_ = Vec3(); p_ = Vec3();
    t_ = 0; tSinceZupt_ = 0;
    stillCount_ = 0;
    active_ = true;
    // The samples since the end of the calibration window belong to the gesture.
    for(int i=jolt-1; i>=0; i--) integrate(accBuf_[bufIndex(i)], gyroBuf_[bufIndex(i)], dtBuf_[bufIndex(i)]);
}

void IncTranslation::end() {
    if(!active_) return;
    active_ = false;
    stats_.durationS = t_;
    stats_.vEnd = toWorld(v_);
    // The hand is still at release: what velocity is left is drift, assumed to grow linearly since the
    // last zero-velocity update -- its effect on the position is half of v_end times that time.
    if(dropDrift) p_ = p_ - v_ * (0.5f * tSinceZupt_);
    stats_.gesture = toWorld(p_);
    total_ = clamp(total_ + stats_.gesture);
    bufCount_ = 0;   // the motion is in the buffer: wait for fresh rest data before the next press
    bufPos_ = 0;
}

IncTranslation::Vec3 IncTranslation::position() const {
    if(!active_) return total_;
    return clamp(total_ + toWorld(p_));
}
