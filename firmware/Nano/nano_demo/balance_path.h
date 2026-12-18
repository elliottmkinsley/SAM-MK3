#pragma once
// Intermediate points use a separate key so existing /kv/bal_hold remains valid.
static const float gateHeight[] = {BAL_UNLOAD, BAL_LOW_HOLD, 0.60f, 0.80f, 1.0f};
static const unsigned long gateTime[] = {450,5000,2000,2000,10000};
struct LiftPoint {
  uint32_t duration;
  float sole,shift,spacing,trim,fr,bl,pitch,roll,effort,motion;
  float score() const { return motion + 0.25f*effort; }
  bool valid() const {
    return duration>=2000 && duration<=10100 && fabsf(sole)<=6.01f &&
      fabsf(shift)<=15.01f && fabsf(spacing)<=4.01f && fabsf(trim)<=4.01f &&
      fr>=-6.01f && fr<=22.01f && bl>=-6.01f && bl<=22.01f &&
      fabsf(pitch)<10 && fabsf(roll)<10 && effort>=0 && effort<50 && motion>=0 && motion<50;
  }
};
struct LiftProfile {
  uint32_t version;
  LiftPoint point[4];
  uint32_t checksum;
  uint32_t hash() const {
    const uint8_t *b=reinterpret_cast<const uint8_t*>(this);
    uint32_t h=2166136261u;
    for(size_t i=0;i<sizeof(*this)-4;++i) h=(h^b[i])*16777619u;
    return h;
  }
};
struct LiftLearning {
  LiftProfile saved={};
  LiftPoint mean={}, recent[4]={}, guide[4]={};
  bool dirty=false;
  uint32_t written=0;
  int returning=0, recoveries=0;
  float differential=0, biasFR=0, biasBL=0, lastTrim=0;
  void load() {
    size_t n=0;
    if(kv_get("/kv/bal_path",&saved,sizeof(saved),&n)!=0 || n!=sizeof(saved) ||
       saved.version!=1 || saved.checksum!=saved.hash()) saved={};
    dirty=false;
  }
  void flush(uint32_t now) {
    if(!dirty || (written && now-written<30000)) return;
    written=now;
    saved.version=1;
    saved.checksum=saved.hash();
    if(kv_set("/kv/bal_path",&saved,sizeof(saved),0)==0) dirty=false;
  }
  void begin() {
    mean={};
    returning=recoveries=0;
    differential=biasFR=biasBL=lastTrim=0;
    for(int i=0;i<4;++i) {
      recent[i]={};
      guide[i]=saved.point[i]; // keep each attempt's references fixed
    }
  }
  void sample(unsigned long ms, float sole, float fr, float bl, float effort) {
    if(!ms || mean.duration>=10000) return;
    mean.duration+=ms;
    const float w=float(ms)/mean.duration;
    auto add=[w](float &avg,float value){avg+=w*(value-avg);};
    add(mean.sole,sole); add(mean.shift,g_balShift); add(mean.spacing,balSpread);
    add(mean.trim,balTrim); add(mean.fr,fr); add(mean.bl,bl);
    add(mean.pitch,filteredPitch); add(mean.roll,filteredRoll);
    add(mean.effort,effort);
    add(mean.motion,hypotf(filteredPitch-g_balP0,filteredRoll-g_balR0)
                       +0.06f*hypotf(balTipRate,balLineRate));
  }
  // A complete run supersedes incompatible points from an old surface.
  void finish() {
    for(int i=0;i<4;i++) {
      const LiftPoint &p=recent[i];
      const LiftPoint &b=saved.point[i];
      if(!p.valid()) continue;
      if(!b.valid() || fabsf(b.shift-p.shift)>.5f || fabsf(b.spacing-p.spacing)>.5f ||
         fabsf(b.sole-p.sole)>.5f || fabsf(b.trim-p.trim)>.5f ||
         fabsf(b.fr-p.fr)>.5f || fabsf(b.bl-p.bl)>.5f) {
        saved.point[i]=p;
        dirty=true;
      }
    }
  }
  void commit(int gate) {
    if(gate<1 || gate>4 || !mean.valid()) return;
    LiftPoint &best=saved.point[gate-1];
    recent[gate-1]=mean;
    if(!best.valid() || fabsf(best.sole-mean.sole)>1.0f ||
       mean.duration>best.duration+400 ||
       (mean.duration+100>=best.duration && mean.score()+0.05f<best.score()*0.92f) ||
       (mean.duration>=gateTime[gate] && best.duration<gateTime[gate])) {
      best=mean;
      dirty=true;
    }
  }
};
static LiftLearning pathLearn;
