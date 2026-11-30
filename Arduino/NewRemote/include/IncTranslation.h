#if !defined(INCTRANSLATION_H)
#define INCTRANSLATION_H

// Incremental translation: while a button is held, estimate how far the remote moves (x, y, z) from the
// IMU; several gestures add up. Plain C++ without Arduino dependencies, so it can be tested on a PC.
//
// Per gesture:
//  - A ring buffer of the last ~290 ms of samples is always kept. On begin(), the mean of its older part gives
//    the reference acceleration g_ref (gravity plus accelerometer offset, body frame). The newest ~80 ms are
//    left out -- pressing the button jolts the remote -- and replayed as the start of the gesture instead.
//  - The gyro bias comes from moments of real rest (the remote still for 200 ms, e.g. lying on the table),
//    tracked all the time. Only if there never was one, the mean gyro rate before the press is used.
//  - While active, the attitude relative to the press is integrated from the gyro alone, the motion
//    acceleration is R*accel - g_ref, and it is integrated twice. Zero-velocity updates (ZUPT): when the
//    acceleration and rotation stay small for ~100 ms, the velocity is set to 0.
//  - On end(), the hand is at rest, so the remaining velocity is drift: it is removed linearly over the
//    time since the last zero-velocity update. The gesture is then added to the total.
//  - No high-pass filter and no leaky integrator: both cut slow parts of the motion.
//
// Frame: world, i.e. z points up (from g_ref) and x/y are horizontal, with the heading given to begin()
// (e.g. the IMU filter's yaw) -- the result doesn't depend on how the remote is held.

class IncTranslation {
public:
    struct Vec3 {
        float x = 0, y = 0, z = 0;
        Vec3() {}
        Vec3(float x_, float y_, float z_): x(x_), y(y_), z(z_) {}
        Vec3 operator+(const Vec3& o) const { return Vec3(x+o.x, y+o.y, z+o.z); }
        Vec3 operator-(const Vec3& o) const { return Vec3(x-o.x, y-o.y, z-o.z); }
        Vec3 operator*(float f) const { return Vec3(x*f, y*f, z*f); }
        float dot(const Vec3& o) const { return x*o.x + y*o.y + z*o.z; }
        Vec3 cross(const Vec3& o) const { return Vec3(y*o.z - z*o.y, z*o.x - x*o.z, x*o.y - y*o.x); }
        float norm() const;
    };
    struct Mat3 {
        float m[3][3] = {{1,0,0},{0,1,0},{0,0,1}};
        Vec3 operator*(const Vec3& v) const {
            return Vec3(m[0][0]*v.x + m[0][1]*v.y + m[0][2]*v.z,
                        m[1][0]*v.x + m[1][1]*v.y + m[1][2]*v.z,
                        m[2][0]*v.x + m[2][1]*v.y + m[2][2]*v.z);
        }
        Mat3 operator*(const Mat3& o) const;
    };

    //! What happened in the last gesture, for tests and tuning.
    struct GestureStats {
        float durationS = 0;
        bool restOK = false;          //!< the ring buffer looked like rest before the press
        float restAccelDevG = 0;      //!< largest deviation of |accel - g_ref| in the buffer, in g
        float restGyroDevDps = 0;     //!< largest deviation of |gyro - bias| in the buffer, in deg/s
        Vec3 vEnd;                    //!< velocity at release before the correction, world frame, m/s
        Vec3 gesture;                 //!< the gesture's displacement after the correction, world frame, m
        int zuptCount = 0;            //!< how often the velocity was set to 0
        bool restBias = false;        //!< gyro bias from a rest phase (true) or from the samples before the press
        float restBiasAgeS = 0;       //!< how old that rest bias was
    };

    static const int BUFFER_LEN = 30;                 //!< ~290 ms at 104 Hz
    static const int JOLT_SAMPLES = 8;                //!< newest ~80 ms: not for the calibration, replayed instead
    static const int STILL_SAMPLES = 21;              //!< ~200 ms of real rest updates the gyro bias
    static const int MIN_CALIB_SAMPLES = 5;           //!< fewer fresh samples: keep the previous calibration
    static constexpr float G = 9.80665f;

    // Thresholds. ZUPT: |motion acceleration| and |rotation rate| below these for ZUPT_SAMPLES samples.
    float zuptAccel = 0.25f;      // m/s^2
    float zuptGyro = 4.0f;        // deg/s
    int zuptSamples = 10;         // ~100 ms
    float restAccelDev = 0.05f;   // g, for GestureStats::restOK
    float restGyroDev = 5.0f;     // deg/s
    float stillAccelDev = 0.015f; // g      -- "real rest" for the gyro bias
    float stillGyroDev = 1.5f;    // deg/s
    bool dropDrift = true;        // remove the velocity at release linearly (recommended)

    //! Every IMU sample: accelerometer in g, gyro in deg/s, both in the same body frame; dt in seconds.
    void addSample(const Vec3& accelG, const Vec3& gyroDps, float dt);
    //! Button pressed: calibrate from the ring buffer and start a gesture. `headingDeg`: rotation of the
    //! remote about the vertical, right-handed (e.g. the IMU filter's yaw), so x/y are fixed in the world.
    void begin(float headingDeg);
    //! Button released: correct the drift and add the gesture to the total (clamped to +-limit per axis).
    void end();
    //! Total back to 0 (the gesture in progress, if any, continues from there).
    void reset() { total_ = Vec3(); }

    bool active() const { return active_; }
    //! World-frame displacement in meters: total plus the gesture in progress.
    Vec3 position() const;
    const GestureStats& lastGesture() const { return stats_; }
    //! Gyro bias from the last rest phase, deg/s; false if there was none yet.
    bool restBias(Vec3& bias) const { bias = restBias_; return haveRestBias_; }
    void setLimit(float meters) { limit_ = meters; }

protected:
    static Mat3 expMap(const Vec3& omegaRad);   // rotation for a rotation vector (Rodrigues)
    Vec3 toWorld(const Vec3& v) const { return world_ * v; }
    Vec3 clamp(const Vec3& v) const;

    void integrate(const Vec3& acc, const Vec3& gyro, float dt);
    int bufIndex(int age) const { return (bufPos_ - 1 - age + 2*BUFFER_LEN) % BUFFER_LEN; }   // age 0 = newest
    void trackRest();

    Vec3 accBuf_[BUFFER_LEN], gyroBuf_[BUFFER_LEN];
    float dtBuf_[BUFFER_LEN];
    int bufCount_ = 0, bufPos_ = 0;
    Vec3 restBias_;
    bool haveRestBias_ = false;
    float sinceRestBiasS_ = 0;

    bool active_ = false;
    Vec3 gRef_, gyroBias_;
    Mat3 R_;            // body now -> body at the press
    Mat3 world_;        // body at the press -> world (rows: x, y, up)
    Vec3 v_, p_;        // in the press frame
    float t_ = 0, tSinceZupt_ = 0;
    int stillCount_ = 0;
    Vec3 total_;        // world frame
    float limit_ = 0.5f;
    GestureStats stats_;
};

#endif // INCTRANSLATION_H
