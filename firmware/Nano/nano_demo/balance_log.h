#pragma once
// Pull-only USB telemetry. No extra serial writes unless a reader requests
// a batch. A slow reader loses old samples instead of delaying the servos.
struct BalanceSample {
  uint32_t ms;
  uint16_t attempt, dwell, hold;
  int16_t pitch, roll, gx, gy, pitchPD, rollPD;
  int16_t shift, spread, trim, sole, reachFR, reachBL;
  uint8_t state, gate, support, led, fr, bl, dabFR, dabBL, flags, imuAge;
  uint8_t motors[8];
};
static_assert(sizeof(BalanceSample)==52, "Balance log format changed");

struct BalanceLog {
  static const uint32_t capacity=1024;
  BalanceSample rows[capacity];
  uint32_t head=0, count=0, last=0, polled=0;
  bool active=false, reading=false, pending=false;
  uint32_t stopped=0, started=0, lastWrite=0;
  // Compact one-second snapshots for retrieval after battery power is removed.
  struct Snapshot {
    uint16_t age, attempt, hold;
    int8_t pitch,roll,sole;
    uint8_t state,fr,bl,dabFR,dabBL,flags,gate;
  };
  static_assert(sizeof(Snapshot)==16,"snapshot format");
  struct Archive {
    uint32_t version, n;
    Snapshot data[60];
    uint32_t checksum;
    uint32_t hash() const {
      const uint8_t *b=reinterpret_cast<const uint8_t*>(this);
      uint32_t h=2166136261u;
      for(size_t i=0;i<sizeof(*this)-4;i++) h=(h^b[i])*16777619u;
      return h;
    }
  } archive={};
  void load() {
    size_t n=0;
    if(kv_get("/kv/bal_log",&archive,sizeof(archive),&n)!=0 || n!=sizeof(archive) ||
       archive.version!=1 || archive.n>60 || archive.hash()!=archive.checksum) archive={};
  }
  static int8_t tenth(int16_t v) { return int8_t(constrain(int(v)/10,-127,127)); }
  void flush(uint32_t now) {
    if(!pending || active || now-stopped<1500 || (lastWrite && now-lastWrite<15000)) return;
    archive={};
    archive.version=1;
    uint32_t previous=0;
    for(uint32_t i=0;i<count && i<head-started && archive.n<60;i++) {
      const BalanceSample &r=rows[(head-1-i)%capacity];
      if(stopped-r.ms>65000) break;
      if(archive.n && previous-r.ms<950 && i+1<head-started) continue;
      previous=r.ms;
      archive.data[archive.n++]={uint16_t(stopped-r.ms),r.attempt,r.hold,tenth(r.pitch),
        tenth(r.roll),tenth(r.sole),r.state,r.fr,r.bl,r.dabFR,r.dabBL,r.flags,r.gate};
    }
    archive.checksum=archive.hash();
    lastWrite=now;
    if(kv_set("/kv/bal_log",&archive,sizeof(archive),0)==0) pending=false;
  }
  uint8_t summary(uint8_t offset,uint8_t *out) const {
    out[0]=archive.n; out[1]=offset; out[2]=pending;
    uint8_t bytes=3;
    while(offset<archive.n && bytes<=203) {
      memcpy(out+bytes,&archive.data[archive.n-1-offset],sizeof(Snapshot));
      bytes+=sizeof(Snapshot); ++offset;
    }
    return bytes;
  }

  bool due(uint32_t now, bool balancing) {
    if (!balancing && !active) return false;
    if (balancing && active && now-last<(reading ? 20u : 100u)) return false;
    if (balancing && !active) { started=head; pending=false; }
    if (!balancing) { stopped=now; pending=true; }
    last=now;
    active=balancing;
    return true;
  }
  void add(const BalanceSample &s) {
    rows[head%capacity]=s;
    ++head;
    if (count<capacity) ++count;
  }
  // Response: sequence of first sample, next writer sequence, 0..4 samples.
  uint8_t read(uint32_t cursor, uint8_t *out, uint32_t now) {
    reading=true;
    polled=now;
    if (head-cursor>count) cursor=head-count;
    memcpy(out,&cursor,4);
    memcpy(out+4,&head,4);
    uint8_t len=8;
    for(int i=0;i<4 && cursor!=head;++i,++cursor) {
      memcpy(out+len,&rows[cursor%capacity],sizeof(BalanceSample));
      len+=sizeof(BalanceSample);
    }
    return len;
  }
};
static BalanceLog balanceLog;
