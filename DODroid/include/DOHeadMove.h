#if !defined(DOHEADMOVE_H)
#define DOHEADMOVE_H

//! The head's rotation from the remote, while the "Head/Move" action is held. The head follows how far the remote
//! turns from where it was when the hold began, so it never jumps to the remote's own rotation; whether the remote
//! sends that absolute or incremental makes no difference. After the hold the head stays for a moment (the delay),
//! then returns to the centre. A new hold meanwhile goes on from where the head is. Angles in degrees.
class DOHeadMove {
public:
  enum { PITCH = 0, ROLL = 1, HEADING = 2, NUM_AXES = 3 };

  //! From the action; may be called at any time, update() does the rest.
  void hold(bool on) { held_ = on; }
  bool held() const { return held_; }

  //! Call regularly with the remote's rotation and the largest deflection per axis.
  void update(const float remote[NUM_AXES], const float range[NUM_AXES], float delaySeconds, float returnSeconds, unsigned long ms) {
    if(held_) {
      for(int i=0; i<NUM_AXES; i++) {
        if(!following_) { start_[i] = angle_[i]; remoteStart_[i] = remote[i]; }
        angle_[i] = limit(start_[i] + wrap(remote[i] - remoteStart_[i]), range[i]);
      }
      following_ = true;
      return;
    }
    if(following_) {
      following_ = false;
      releasedMS_ = ms;
      for(int i=0; i<NUM_AXES; i++) start_[i] = angle_[i];
    }
    float t = float(ms - releasedMS_)/1000.0f - delaySeconds;
    if(t <= 0) return;
    float left = t < returnSeconds ? 1.0f - t/returnSeconds : 0.0f;
    for(int i=0; i<NUM_AXES; i++) {
      angle_[i] = start_[i]*left;
      if(left == 0) start_[i] = 0;              // stays centred, also when ms wraps
    }
  }

  float angle(int axis) const { return angle_[axis]; }

protected:
  static float wrap(float a) { while(a > 180) a -= 360; while(a < -180) a += 360; return a; }   // heading: past +-180
  static float limit(float a, float range) { return a > range ? range : (a < -range ? -range : a); }

  bool held_ = false;
  bool following_ = false;
  float angle_[NUM_AXES] = {0, 0, 0}, start_[NUM_AXES] = {0, 0, 0}, remoteStart_[NUM_AXES] = {0, 0, 0};
  unsigned long releasedMS_ = 0;
};

#endif
