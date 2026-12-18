#pragma once
// Measure the end of recovery, keeping the touchdown peak separate.
// All tilt samples are relative to the four-foot reference, in degrees.
struct LandingWindow {
  float p=0, r=0, distance=0, rate2=0;
  unsigned n=0;
  void add(float pitch,float roll,float speed) {
    ++n;
    p+=(pitch-p)/n;
    r+=(roll-r)/n;
    distance+=(hypotf(pitch,roll)-distance)/n;
    rate2+=(speed*speed-rate2)/n;
  }
};
struct LandingCheck {
  LandingWindow previous, current;
  unsigned long start=0, elapsed=0;
  float residual=0;
  bool settled=false;
  void reset() { *this=LandingCheck{}; }
  bool update(unsigned long ms,float pitch,float roll,float speed,float &typical) {
    const unsigned long earliest=(unsigned long)demoClamp(typical-140,400,750);
    const unsigned long deadline=(unsigned long)demoClamp(typical+650,1100,1600);
    current.add(pitch,roll,speed);
    if(ms-start<100) return false;
    elapsed=ms;
    residual=(previous.distance+current.distance)*.5f;
    // Two consecutive blocks must be quiet. Reject outward drift even if
    // the mean tilt is small, and keep waiting while still moving inward.
    const float delta=hypotf(current.p-previous.p,current.r-previous.r);
    const bool quiet=previous.n>=3 && current.n>=3 && ms-start<=150 &&
      current.rate2<25 && previous.rate2<25 && speed<7 &&
      delta<.18f && current.distance-previous.distance<.08f &&
      current.distance<.95f && residual<.95f;
    settled=ms>=earliest && quiet && (residual<.8f || ms>=deadline);
    if(settled) {
      typical=demoClamp(.75f*typical+.25f*float(ms),400,1100);
      return true;
    }
    if(ms>=deadline) return true;
    previous=ms-start<=150 ? current : LandingWindow{};
    current=LandingWindow{};
    start=ms;
    return false;
  }
};
static LandingCheck landing;
static float typicalLanding[2];
