#include <cassert>
// Host simulation of the demo + trot + led logic. Includes the REAL
// .ino sources with a tiny Arduino stub so logic bugs show up offline.
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <cstdlib>
using std::min; using std::max; using std::isfinite;
#define PI 3.14159265358979f
#define HIGH 1
#define LOW 0
#define OUTPUT 1
enum { LEDR = 100, LEDG, LEDB };
static unsigned long g_now = 0;
unsigned long millis() { return g_now; }
void pinMode(int, int) {}
static int ledState[3];
void digitalWrite(int p, int v) { if (p >= LEDR && p <= LEDB) ledState[p - LEDR] = v; }
template <class T> T constrain(T v, T a, T b) { return v < a ? a : (v > b ? b : v); }
namespace arduino { struct UART { int sent = 0; void write(const uint8_t*, int n) { sent += n; } }; }
arduino::UART NiclaSerial;

static uint8_t archiveBuf[1024];
static size_t archiveN=0;
static size_t kvsz=0, pathsz=0;
static uint8_t kvbuf[256], pathbuf[256];
int kv_set(const char* key,const void* data,size_t n,uint32_t) {
  bool path=strcmp(key,"/kv/bal_path")==0;
  if(!strcmp(key,"/kv/bal_log")) {
    assert(n<=sizeof(archiveBuf)); memcpy(archiveBuf,data,n); archiveN=n; return 0;
  }
  if(n>256) return 1;
  memcpy(path?pathbuf:kvbuf,data,n);
  (path?pathsz:kvsz)=n;
  return 0;
}
int kv_get(const char* key,void* data,size_t n,size_t* actual) {
  bool path=strcmp(key,"/kv/bal_path")==0;
  if(!strcmp(key,"/kv/bal_log")) {
    *actual=archiveN; memcpy(data,archiveBuf,min(n,archiveN)); return 0;
  }
  *actual=path?pathsz:kvsz;
  if(!*actual) return 1;
  memcpy(data,path?pathbuf:kvbuf,min(n,*actual));
  return 0;
}

#include "balance_log.h"
#include "demo_types.h"

// Pieces of nano_demo.ino that the modules use.
static const float STANDING_POSITION[8] = {145, 25, 35, 155, 145, 25, 35, 155};
static const float DOG_SIT_POSITION[8]  = {138, 38,  42, 142, 117,  4,  63, 176};
static const int pitchSign[8] = {+1,+1,+1,+1,-1,-1,-1,-1};
static const int rollSign[8]  = {+1,+1,-1,-1,+1,+1,-1,-1};
static const int motorsUpBack[8] = {-1,-1,1,1,-1,-1,1,1};
static const float pitchWeight[8] = {1,0.2f,1,0.2f,1,0.2f,1,0.2f};
static const float rollWeight[8]  = {1,0.2f,1,0.2f,1,0.2f,1,0.2f};
static float lastCorrectionPitch=0,lastCorrectionRoll=0;
static float gz = 0, gx = 0, gy = 0, filteredPitch = 0, filteredRoll = 0;
static float g_simTargetYaw = 200.0f;  // fake iPad position (world yaw)
static bool  g_simLocked = false;
bool neckHaveConfirmedTrack(uint32_t) { return g_simLocked; }
float commandedNeckAngle = 95;

// prototypes the Arduino builder would generate
void ledSet(uint8_t); uint8_t ledGet(); void ledInit(); void ledUpdate(unsigned long);
void trotReset(); void trotSetDrive(float, float, float); bool trotIsStill();
uint32_t trotCyclesCompleted(); void trotUpdate(unsigned long, uint16_t);
void trotFrame(const float[8], float[8]); const TrotParams& trotGetParams();
void trotResetEngine(); void trotForceKind(int8_t); uint8_t trotStepsPerCycle();
bool trotSetGaitKind(uint8_t); static bool isDemoMode(int); void trotSanitize(TrotParams&); void trotSanitizeKind(TrotParams&, uint8_t);

#include "led.ino"
#include "trot.ino"
#include <cassert>
#undef assert
#define assert(x) do { if (!(x)) { fprintf(stderr,"FAIL line %d: %s\n",__LINE__,#x); exit(1); } } while(0)
static bool balImuReady=true;
static unsigned long balImuMs;
static bool balLoopStall=false;
#include "demo.ino"


// Two-leg balance: theta = tilt across the FL-BR line (+ toward FR).
// Unstable pendulum unless a dab foot is down on the falling side.
// Servo lag 40 ms on the legs. Shoves at the given times.
static float COM_OFF = -15.0f;
static int balanceTest(float shove1, float shove2) {
  ledInit();
  demoStart(15, 0);
  float legs[8]; float th = 0.0f, om = 0.0f;
  float lagFR = 0, lagBL = 0;     // actual foot height (0 = up, 1 = down)
  int latches = 0; bool wasDown[2] = {false,false};
  float maxTh = 0;
  for (g_now = 1; g_now < 180000; g_now += 10) {     // 100 Hz loop
    const float dt = 0.01f;
    // plant only while two-legged
    // Lifted feet still touch until lift ~0.3; after that the body is on
    // the diagonal and grows less stable the higher they go. The COM
    // starts OFF the line (COM_OFF), so the feet must find the sweet spot.
    const float L = g_balLift;
    const float air = L > 0.3f ? (L - 0.3f) / 0.7f : 0.0f;
    const bool twoLeg = g_balActive;
    lagFR += (g_dab[0] - lagFR) * dt / 0.04f;
    lagBL += (g_dab[1] - lagBL) * dt / 0.04f;
    float acc = 0;
    if (twoLeg) {
      acc = (60.0f * air - 200.0f * (1.0f - air)) * th - (0.5f + 20.0f * (1.0f - air)) * om;
      acc += air * (COM_OFF - 3.75f * g_balShift);     // COM offset vs foot shift
      if (fabsf(th) < 0.8f) acc -= 90.0f * air * th;   // small foot width: a little passive stability
      if (lagFR > 0.9f && th > 0) acc += -900.0f * th - 40.0f * om;   // FR foot catches
      if (lagBL > 0.9f && th < 0) acc += -900.0f * th - 40.0f * om;
      if (fabsf(g_now - shove1 * 1000) < 6) om += 25.0f;   // shove toward FR
      if (fabsf(g_now - shove2 * 1000) < 6) om -= 25.0f;   // toward BL
      if (g_now % 700 == 1) om += ((rand() % 100) - 50) * 0.05f;   // small noise
    } else { th *= 0.9f; om = 0; }
    om += acc * dt; th += om * dt;
    if (g_demoStep == BA_LIFT) maxTh = max(maxTh, fabsf(th));
    filteredRoll = 0.7071f * th; filteredPitch = -0.7071f * th;
    gx = 0.7071f * om; gy = -0.7071f * om;
    balImuMs = g_now;
    demoUpdate(g_now, legs);
    for(float a : legs) assert(isfinite(a) && a>=0 && a<=180);
    for (int k = 0; k < 2; k++) { if (g_dabLatched[k] && !wasDown[k]) latches++; wasDown[k] = g_dabLatched[k]; }
    if (g_demoDone) { printf("done at %.2fs\n", g_now/1000.0); break; }
  }
  printf("dab latches=%d  max |tilt|=%.1f deg\n", latches, maxTh);
  assert(g_demoDone && g_balHoldMs >= BAL_HOLD_MAX_MS);
  return 0;
}

// Replay a catch followed by a persistent lean inside the old dead zone.
// No simulated physics here: provide exactly the same samples each run.
static void replay(int sign) {
  float legs[8];
  filteredPitch=filteredRoll=gx=gy=0;
  demoStart(15,0);
  bool yellow=false, recovered=false, resumed=false;
  for (unsigned long t=10; t<=33500; t+=10) {
    const float tip = t<16000 ? 0 : t<16250 ? 5*sign : t<19500 ? 1.9f*sign : 0;
    filteredRoll=0.7071f*tip; filteredPitch=-filteredRoll;
    balImuMs=g_now=t;
    demoUpdate(t,legs);
    if (t<600) assert(demoWantsBalance());
    if (ledGet()==SCENE_YELLOW) yellow=true;
    if (yellow && t<19500 && ledGet()==SCENE_WHITE && g_balLift==0) {
      for(int i=0;i<8;i++) assert(fabsf(legs[i]-STANDING_POSITION[i])<0.01f);
      recovered=true;
    }
    if (recovered && g_balLift>.1f) resumed=true;
  }
  assert(yellow && recovered && resumed);
}

static void crookedEntry() {
  float legs[8];
  g_lastLegs[2]=3; // stale raised leg from an interrupted action
  demoSeedPose(STANDING_POSITION);
  demoStart(15,0);
  filteredRoll=5; filteredPitch=gx=gy=0;
  bool cyan=false;
  for(unsigned long t=0;t<8500;t+=10) {
    balImuMs=g_now=t;
    demoUpdate(t,legs);
    assert(!g_balActive && g_balLift==0);
    for(int i=0;i<8;++i) assert(legs[i]==STANDING_POSITION[i]);
    if(ledGet()==SCENE_CYAN) cyan=true;
    if(g_demoDone) break;
    assert(demoWantsBalance());
  }
  assert(!cyan && !g_demoDone && g_demoStep==BA_PREP);
  filteredRoll=0;
}

static void repeatedCatches(int sign) {
  float legs[8];
  demoStart(15,0);
  bool changedShift=false, changedSpacing=false, changedReach=false;
  float best=-1;
  for(unsigned long t=10;t<240000;t+=10) {
    float tip = t<165000 && g_demoStep==BA_LIFT && g_balLift>.15f ? (balCatchMs ? 1.9f : 5.f)*sign : 0;
    filteredRoll=.7071f*tip; filteredPitch=-filteredRoll;
    balImuMs=g_now=t;
    demoUpdate(t,legs);
    assert(balTopScore>=best);
    best=balTopScore;
    if(balRetries==1) assert(sign*balSeed.shift>0);
    changedShift |= balSeed.shift!=0;
    changedSpacing |= balSeed.spacing!=0;
    changedReach |= balSeed.reach!=0;
    assert(fabsf(balSeed.shift)<=5 && fabsf(balSeed.spacing)<=4 && fabsf(balSeed.reach)<=4);
    for(float a:legs) assert(isfinite(a) && a>=0 && a<=180);
    if(t<165000) assert(!g_demoDone);
    if(g_demoDone) break;
  }
  assert(changedShift && changedSpacing && changedReach);
  assert(balRetries>2 && g_demoDone && g_balHoldMs>=10000 && g_balLift==0);
  printf("recovered after %lu retries at %lu ms\n",balRetries,g_now);
}

static void stalledLift() {
  float legs[8];
  demoStart(15,0);
  assert(balSeed.shift==0 && balSeed.spacing==0 && balSeed.reach==0);
  for(unsigned long t=10;t<=27500;t+=10) {
    filteredRoll=g_demoStep==BA_LIFT ? 0.9f : 0;
    filteredPitch=-filteredRoll;
    balImuMs=g_now=t;
    demoUpdate(t,legs);
  }
  assert(!g_demoDone && balRetries==1);
  balImuReady=false;
  for(unsigned long t=27510;t<=29500;t+=10) {
    demoUpdate(t,legs);
    if(g_demoDone) break;
  }
  assert(g_demoDone && !g_balActive);
  balImuReady=true;
}

// Fixed support-edge model. Sample the actual common stance command at
// unloading. Once tipped onto an edge, the foot stays there until unloaded.
static void fixedEdge(int sign, int retries) {
  float legs[8]={};
  demoStart(15,0);
  bool onEdge=false, loaded=false;
  for(unsigned long t=10;t<130000;t+=10) {
    if(g_balLift<.1f) loaded=onEdge=false;
    if(!loaded && g_balLift>=.30f) {
      const float shift=((STANDING_POSITION[1]-legs[1])+(legs[7]-STANDING_POSITION[7]))*.5f;
      loaded=true;
      onEdge=sign*shift<0.8f;
    }
    const float tip=onEdge ? 1.9f*sign : 0;
    filteredRoll=.7071f*tip; filteredPitch=-filteredRoll;
    balImuMs=g_now=t;
    demoUpdate(t,legs);
    if(g_demoDone) break;
  }
  printf("edge run %lu done %d retry %lu hold %lu shift %.2f\n",g_now,g_demoDone,balRetries,g_balHoldMs,balSeed.shift);
  assert(g_demoDone && balRetries==retries && g_balHoldMs>=10000);
  assert(sign*balSeed.shift>=.8f);
  printf("fixed edge %d: shift %.1f, hold %lu ms\n",sign,balSeed.shift,g_balHoldMs);
}

static void freshBoard() {
  kvsz=pathsz=0; balLastWrite=pathLearn.written=0; loadBalanceMemory();
}

static void memoryTest() {
  freshBoard();
  demoStart(15,0);
  balSeed={1,1,-1};
  startTrial(0);
  g_balGood=true; g_balLift=1;
  balSpread=2; balTrim=-1; balSwing=3;
  for(int i=1;i<=500;i++) {
    g_balShift = i%2 ? 2.f : 4.f;
    g_balHoldMs=i*10;
    rememberHold(10);
    if(i<200) assert(!balSaved.ms);
  }
  assert(!kvsz && balSaved.ms==5000 && fabsf(balSaved.shift-3)<.01f);
  g_balShift=-5; balTrim=3; balSwing=-6;
  g_balGood=false; rememberHold(10);
  learnRetry();
  assert(balRecall.ms==5000 && balSeed.shift==1);
  flushBalanceMemory(6000);
  assert(!balDirty && kvsz==sizeof(balSaved));
  balSaved={}; loadBalanceMemory();
  assert(balSaved.ms==5000);
  demoStart(15,0);
  float legs[8];
  filteredRoll=filteredPitch=gx=gy=0;
  for(unsigned long t=10;t<=55000 && g_balHoldMs<2500;t+=10) {
    balImuMs=g_now=t; demoUpdate(t,legs);
    if(t<2000) assert(fabsf(legs[1]-STANDING_POSITION[1])<.01f);
  }
  assert(g_balGood && g_balHoldMs>2000 && balSaved.ms==5000);
  assert(fabsf(g_balShift-3)<.02f && fabsf(balTrim+1)<.02f);
  assert(fabsf(balSpread-2)<.02f && fabsf(currentReach()-12)<.02f);
  kvbuf[10]^=1; loadBalanceMemory();
  assert(!balSaved.ms);
  puts("5s hold retained, restored, shorter hold ignored, corrupt data rejected");
}

// Synthetic edge: body is level until the selected foot takes load.
// A one-degree fore/aft correction changes its response to the pulse.
// Use actual motor targets, not the controller's pass/reject flag.
static void supportTest(int foot, int direction, int stage, bool both=false) {
  freshBoard();
  demoStart(15,0);
  float legs[8]; int rejected=0, checks=0;
  float lastPulse=0;
  for(unsigned long t=10;t<240000;t+=10) {
    float line=0;
    if(g_demoStep==BA_LIFT && supportSide>=0) {
      const int k=supportSide;
      const float shift=k ? legs[7]-155 : 25-legs[1];
      const float pulse=legs[0]-145;
      if(fabsf(pulse)>.9f && fabsf(lastPulse)<.9f) ++checks;
      lastPulse=pulse;
      const bool poor=(both || k==foot) && supportStage==stage && direction*shift<.8f;
      line=pulse*(poor ? (stage==0 ? 1.6f : 1.f) : .20f);
      assert(g_balLift < SUPPORT_HEIGHT[stage]+.01f || supportStage>stage);
      assert(!g_balGood);
    }
    filteredPitch=filteredRoll=.7071f*line;
    gx=gy=0;
    balImuMs=g_now=t;
    demoUpdate(t,legs);
    if(supportReject) {
      assert(!g_balGood && !supportPulse);
      assert(both || supportReject==foot+1);
      rejected |= 1<<(supportReject-1);
    }
    if(g_demoDone) break;
  }
  assert(g_demoDone && g_balHoldMs>=10000 && supportStage==2 && checks>=4);
  assert(rejected==(both ? 3 : (1<<foot)));
  const float fl=balSeed.shift+balSeed.spacing, br=balSeed.shift-balSeed.spacing;
  assert((foot ? br : fl)*direction>=.8f);
  if(!both) assert(fabsf(foot ? fl : br)<.01f);
  else assert(br*direction>=.8f);
  printf("support stage %d: corrected FL=%.1f BR=%.1f after %lu retries\n",stage,fl,br,balRetries);
}

static void responseChecks() {
  for(int scenario=0; scenario<3; ++scenario) {
    resetSupport();
    g_balLift=.33f;
    balTipRate=balLineRate=0;
    for(unsigned long t=0;t<=820;t+=10) {
      if(scenario!=2) balImuMs=t;
      balLineRate=(scenario==0 && t==300) ? 13.f : 0.f;
      const float residual=(scenario==1 && t>=310) ? .65f : 0;
      assert(checkSupport(t,true,true,0,residual));
      if(supportReject) break;
    }
    if(scenario==2) assert(supportSide==-1 && !supportReject);
    else assert(supportReject==1 && supportPulse==0);
    assert(supportStage==0);
  }
}

// Sudden drop, brief rebound, then a second catch on the same corner.
// Synthetic angles based on the timing in the video, not measured IMU data.
static void doubleCatch(int sign) {
  freshBoard();
  demoStart(15,0);
  float legs[8], maxTravel=0, rise=0, previous=0, previousDab=0;
  int k=sign==1 ? 0 : 1;
  bool recovered=false;
  unsigned long impact=0;
  for(unsigned long t=10;t<=65000;t+=10) {
    if(!impact && g_balGood && g_balHoldMs>=300) impact=t;
    const int ms=impact ? int(t-impact) : -1;
    const int phase=ms>=3000 ? ms-3000 : ms;
    float tip=phase<0 ? 0 : phase<150 ? 5 : phase<240 ? -1.8f : 0;
    if(phase>=430 && phase<510) tip=1.8f;
    filteredRoll=.7071f*sign*tip;
    filteredPitch=-filteredRoll;
    gx=gy=0;
    balImuMs=g_now=t;
    demoUpdate(t,legs);
    if(ms>=100 && ms<740) assert(g_dab[k]>.95f);
    if(ms==2900) assert(g_dab[k]<.25f);
    if(ms==3100) assert(g_demoStep==BA_LOWER && g_dab[k]>=.98f);
    if(ms>=0 && ms<2900) {
      maxTravel=max(maxTravel,fabsf(g_balShift-previous));
      rise=max(rise,previousDab-g_dab[k]);
    }
    if(ms>3000 && g_demoStep==BA_PREP) { recovered=true; break; }
    previous=g_balShift; previousDab=g_dab[k];
  }
  assert(maxTravel<=.1201f && rise<=.00386f && recovered);
  assert(balRetries==1 && sign*balSeed.shift>0);
  printf("same-side catches: peak shift %.1f deg/s, release %.2f/s, relevel %d\n",
         maxTravel*100,rise*100,recovered);
}

static void stagedLift(int sign) {
  freshBoard();
  demoStart(15,0);
  float legs[8];
  bool interrupted=false, split=false;
  unsigned long disturbed=0, firstPause=0;
  balanceLog.reading=true;
  for(unsigned long t=10;t<60000;t+=10) {
    float tip=0;
    if(g_balLift>.03f && g_balLift<.10f) tip=.8f*sign;
    if(g_balLift==BAL_UNLOAD && !firstPause) firstPause=t;
    if(balGate==1 && balDwellMs>=1000 && !interrupted) {
      tip=1.3f*sign; interrupted=true; disturbed=t;
    }
    filteredRoll=.7071f*tip; filteredPitch=-filteredRoll;
    gx=gy=0; balImuMs=g_now=t;
    demoUpdate(t,legs);
    if(g_balLift>BAL_UNLOAD) assert(firstPause && t-firstPause>=450);
    if(g_balLift>BAL_LOW_HOLD) assert(disturbed && t-disturbed>=5000);
    if(g_balLift>0 && g_demoStep==BA_LIFT) {
      const float fr=(35-legs[2])/33, bl=(legs[4]-145)/33;
      assert(fabsf(fr-bl)<=BAL_MAX_LEAD+.0001f);
      if(sign*(bl-fr)>.03f) split=true;
      assert(fabsf(fr-demoAirFraction(2))<.0001f);
      assert(fabsf(bl-demoAirFraction(4))<.0001f);
    }
    if(g_demoDone) break;
  }
  assert(interrupted && split && g_demoDone && !balRetries);
  printf("staged lift %d: independent motion and dwell restart passed\n",sign);
}

// A synthetic loss of support at a fixed height until three progressively
// larger corrections have been applied. Check that learning is mirrored.
static void sameHeight(int sign) {
  freshBoard();
  demoStart(15,0);
  float legs[8];
  unsigned long prior=0;
  bool slower=false;
  for(unsigned long t=10;t<240000;t+=10) {
    const float before=g_balLift;
    float tip=0;
    if(g_demoStep==BA_LIFT && before>=.55f && sign*balSeed.shift<2.9f)
      tip=(balCatchMs ? 1.9f : 5.f)*sign;
    filteredRoll=.7071f*tip; filteredPitch=-filteredRoll;
    gx=gy=0; balImuMs=g_now=t;
    demoUpdate(t,legs);
    if(balRetries && before>.48f && before<.50f && g_balLift>before) {
      assert(g_balLift-before<.00051f); slower=true;
    }
    if(prior!=balRetries) {
      assert(balRiskSide==sign && balRiskCount==int(balRetries));
      assert(fabsf(balRiskHeight-.55f)<.01f);
      assert(sign*balSeed.shift==float(balRetries));
      assert(-sign*balSeed.reach==float(balRetries-1));
      prior=balRetries;
    }
    if(g_demoDone) break;
  }
  assert(g_demoDone && slower && prior==3 && g_balHoldMs>=10000);
  printf("repeated loss %d at %.2f: shift %.1f reach %.1f, hold %lu ms\n",
         sign,balRiskHeight,balSeed.shift,balSeed.reach,g_balHoldMs);
  demoStart(15,0);
  assert(!balRiskCount && !balRiskSide);
}

static void riskLimits() {
  freshBoard();
  demoStart(15,0);
  balFailureSide=1; balFailureHeight=.7f;
  for(int i=0;i<3;i++) assert(retryAtRiskHeight());
  assert(!retryAtRiskHeight() && balRiskCount==4);
  balFailureHeight=.25f;
  assert(retryAtRiskHeight() && balRiskCount==1);
  balFailureSide=-1;
  assert(retryAtRiskHeight() && balRiskCount==1 && balRiskSide==-1);
  g_balLift=.35f;
  filteredPitch=filteredRoll=0;
  recordTrial(100,10);
  assert(!balFailureSide);
}

// Drive pitch from the actual two commanded leg lifts. Opposite natural
// pitch changes should cancel; only the imposed sole bias remains.
static void soleTest(int flat, int slope, bool blocked=false) {
  freshBoard();
  demoStart(15,0);
  float legs[8]; memcpy(legs,STANDING_POSITION,sizeof(legs));
  float previousTrim=0;
  int expected=0, active=-1, pairs=0;
  bool midpoint=false, complete=false;
  unsigned long landed=0;
  for(unsigned long t=10;t<65000;t+=10) {
    const float fr=(35-legs[2])/11, bl=(legs[4]-145)/11;
    const float bias=blocked ? 0.85f : slope*0.40f*(flat-(legs[1]-25));
    filteredPitch=0.1f+fr*(bias-.35f)+bl*(bias+.35f);
    filteredRoll=gx=gy=0;
    balImuMs=g_now=t;
    demoUpdate(t,legs);
    if(g_demoStep==BA_LIFT) {
      assert(!blocked && solePassed && pairs>0 && active==-1);
      assert(fabsf(soleTrim-flat)<.01f);
      assert(fabsf(legs[0]-145-.66f*flat)<.001f);
      assert(fabsf(legs[1]-25-flat)<.001f);
      complete=true;
      break;
    }
    assert(!g_demoDone && !g_balActive && !g_balLift);
    const bool upFR=legs[2]<34.99f, upBL=legs[4]>145.01f;
    assert(!(upFR && upBL));
    assert(fabsf(soleTrim)<=6.001f);
    if(upFR || upBL) {
      assert(previousTrim==soleTrim);
      if(active<0) {
        assert(t-landed>=350);
        active=upFR?0:1;
        assert(active==expected);
      }
    } else if(active>=0) {
      if(active==1) ++pairs;
      expected=1-active; active=-1; landed=t;
    }
    midpoint |= soleMidpoint;
    previousTrim=soleTrim;
  }
  if(blocked) assert(!complete && pairs>=7);
  else assert(complete && (flat==0 || midpoint));
  printf("sole target %d slope %d: %d pairs, midpoint %d, passed %d\n",flat,slope,pairs,midpoint,complete);
}

static void soleFault() {
  freshBoard(); demoStart(15,0);
  float legs[8];
  filteredPitch=filteredRoll=gx=gy=0;
  bool interrupted=false;
  for(unsigned long t=10;t<6000;t+=10) {
    if(soleLift>.8f) interrupted=true;
    if(!interrupted) balImuMs=t;
    g_now=t; demoUpdate(t,legs);
    if(g_demoDone) break;
  }
  assert(interrupted && g_demoDone && !soleLift && !g_balActive);
  for(int i=0;i<8;i++) assert(fabsf(legs[i]-STANDING_POSITION[i])<.001f);
}

static void profileRecovery() {
  freshBoard(); demoStart(15,0);
  float legs[8];
  bool shoved=false, returned=false, split=false;
  unsigned long low=0;
  for(unsigned long t=10;t<95000;t+=10) {
    float tip=0;
    if(!shoved && g_balLift>.71f) { tip=3.2f; shoved=true; }
    float line=(g_balLift>.44f && g_balLift<.53f) ? .8f : 0;
    filteredPitch=.7071f*(line-tip); filteredRoll=.7071f*(line+tip);
    gx=gy=0; g_now=balImuMs=t;
    demoUpdate(t,legs);
    if(g_balLift==.4f && balGate==1) low+=10;
    if(g_balLift>.40f) assert(low>=4990);
    if(line && fabsf(independentReach(0)-independentReach(1))>1) split=true;
    if(shoved && balGate==2 && fabsf(g_balLift-.60f)<.001f) returned=true;
    if(g_demoDone) break;
  }
  assert(shoved && returned && split && !balRetries && g_demoDone);
  flushBalanceMemory(g_now);
  pathLearn.saved={}; balSaved={};
  loadBalanceMemory();
  for(int i=0;i<4;i++) {
    assert(pathLearn.saved.point[i].valid());
    assert(pathLearn.saved.point[i].duration>=gateTime[i+1]);
  }
  assert(balSaved.ms==10000);
  pathbuf[55]^=1;
  loadBalanceMemory();
  assert(!pathLearn.saved.point[0].valid() && balSaved.ms==10000);
  puts("5s low hold, independent reaches, 60% recovery, four saved points and corrupt profile passed");
}

static void rejectCancellation() {
  for(int scenario=0;scenario<5;scenario++) {
    freshBoard(); demoStart(15,0);
    for(int k=0;k<2;k++) {
      soleTestData[k]={};
      soleTestData[k].samples=25; soleTestData[k].tail=10;
      solePitch[k]=soleTestData[k].bias=(k?-1:1)*(scenario==0?1.95f:.15f);
    }
    if(scenario==1) soleTestData[0].rate=22;
    if(scenario==2) soleTestData[1].effort=2;
    if(scenario==3) soleTestData[0].residual=1;
    evaluateSoles();
    assert(!solePassed);
    if(scenario==4) soleTestData[0].peak=1.3f;
    evaluateSoles();
    assert(!solePassed);
  }
  puts("opposite tilt cancellation, fast motion, high effort, poor settling and inconsistent retest rejected");
}

static void relevelChecks() {
  for(int scenario=0;scenario<4;scenario++) {
    freshBoard(); demoStart(15,0);
    float legs[8];
    balImuReady=true;
    filteredPitch=filteredRoll=gx=gy=0;
    soleTarget=-2; soleTrim=-2;
    demoGoto(BA_SOLE,0);
    g_now=balImuMs=10; demoUpdate(10,legs);
    // Last recorded state in 115703: BL confirmation blocked at -2.
    soleLeg=1; soleConfirm=true;
    bool released=false,reprobed=false,centered=false;
    for(unsigned long t=20;t<=25000;t+=10) {
      const bool recovered=(scenario==0 && t>=3000) || (scenario==1 && t>=7000);
      filteredPitch=recovered?0:-1.50f; filteredRoll=recovered?0:.70f;
      gx=.4f; gy=.2f;
      if(scenario!=3 || t<2600) balImuMs=t;
      g_now=t; demoUpdate(t,legs);
      if(g_demoStep==BA_RELEVEL) {
        if(!released) assert(t==2210);
        released=true;
        assert(!demoSoleTesting() && demoWantsBalance() && !demoTwoLegBalance());
        assert(!soleConfirm && !solePassed && soleLift==0 && !g_balLift);
        if(fabsf(soleTrim)<.001f) centered=true;
      }
      if(!recovered) assert(!soleLift && !g_balLift);
      if(released && g_demoStep==BA_SOLE && !reprobed) {
        assert(soleLeg==0 && !soleConfirm && !solePassed);
        assert(t>=(scenario==0?3600UL:7600UL));
        reprobed=true;
      }
      if(g_demoStep==BA_LIFT || g_demoDone) break;
    }
    assert(released);
    if(scenario<2) assert(reprobed && centered==(scenario==1) && g_demoStep==BA_LIFT && solePassed);
    if(scenario==2) assert(centered && !reprobed && g_demoStep==BA_RELEVEL);
    if(scenario==3) assert(g_demoDone && faultCode==BF_STALE);
  }
  puts("white stall: relevel, neutral fallback, full retest, tilt and stale IMU checks passed");
}

static void faultChecks() {
  float legs[8];
  for(int scenario=0;scenario<6;scenario++) {
    freshBoard(); demoStart(15,0);
    filteredPitch=filteredRoll=gx=gy=0;
    balImuReady=true; balLoopStall=false;
    demoGoto(BA_PREP,0);
    for(unsigned long t=10;t<=200;t+=10) {
      balImuMs=g_now=t; demoUpdate(t,legs);
    }
    g_now=350;
    if(scenario==1) filteredPitch=22;
    if(scenario==2) gx=320;
    if(scenario==3) balLoopStall=true;
    if(scenario>=1 && scenario<=3) balImuMs=g_now;
    demoUpdate(g_now,legs);
    assert(g_demoStep==BA_CATCH);
    assert(faultCode==(scenario==1?BF_TILT:scenario==2?BF_RATE:scenario==3?BF_LOOP:BF_STALE));
    assert(faultAge==(scenario>=1 && scenario<=3 ? 0 : 150));
    filteredPitch=gx=0; balLoopStall=false;
    for(unsigned long t=360;t<3700;t+=10) {
      if(scenario!=4) balImuMs=t;
      if(scenario==5) filteredRoll=2;
      g_now=t; demoUpdate(t,legs);
      if(g_demoStep==BA_PREP || g_demoDone) break;
    }
    if(scenario==0 || scenario==3) {
      assert(timingRetried && g_demoStep==BA_PREP && g_now>=1550 && !g_balLift);
      g_now+=150; demoUpdate(g_now,legs);
      assert(g_demoStep==BA_CATCH && !recoverTiming);
    } else assert(g_demoDone && !timingRetried);
  }
  assert(motionFault(g_now,NAN,0,0,0)==BF_INVALID);
  TransferControl c;
  for(int sign : {-1,1}) {
    c.resetTrial();
    for(int i=0;i<40;i++) assert(!c.drifting(.01f,sign*1.1f,0,true));
    assert(!c.drifting(.01f,0,0,true));
    bool flagged=false;
    for(int i=0;i<60;i++) flagged|=c.drifting(.01f,sign*(.9f+.01f*i),0,true);
    assert(flagged);
  }
  puts("fault codes, single quiet restart, persistent loss, tilt, rate and slow drift passed");
}

static void transferChecks() {
  // Projected IMU readings from 113650. Baseline roll minus pitch
  // estimated from pre-lift samples (attempt 1 uses attempt 2's baseline).
  struct Reading { int ms; float tip,rate; };
  const Reading data[3][16]={
    {{39349,-0.516f,1.131f}, {39461,-0.728f,-0.071f}, {39573,-0.587f,3.253f}, {39692,-0.311f,7.071f}, {39805,-0.792f,1.343f}, {39908,-0.955f,-0.424f}, {40027,-1.273f,0.636f}, {40142,-1.386f,-0.212f}, {40254,-1.619f,-0.636f}, {40361,-1.697f,1.061f}, {40477,-1.648f,2.687f}, {40597,-1.916f,0.566f}, {40717,-2.015f,0.495f}, {40834,-2.015f,0.707f}, {40950,-2.227f,0.707f}, {41067,-2.496f,-1.131f}},
    {{71349,-0.990f,-1.343f}, {71471,-1.075f,1.768f}, {71589,-1.195f,0.424f}, {71705,-1.315f,-0.071f}, {71805,-1.244f,1.556f}, {71926,-1.400f,0.566f}, {72044,-1.386f,1.697f}, {72157,-1.513f,0.000f}, {72276,-1.598f,0.141f}, {72392,-1.669f,0.424f}, {72511,-1.584f,2.263f}, {72625,-1.704f,1.485f}, {72739,-1.803f,-0.354f}, {72852,-2.015f,-1.626f}, {72969,-1.980f,0.778f}, {73086,-2.128f,-0.212f}},
    {{141007,-0.212f,2.121f}, {141121,-0.396f,0.000f}, {141238,-0.516f,1.202f}, {141356,-0.354f,4.101f}, {141468,-0.481f,0.778f}, {141582,-0.877f,1.202f}, {141697,-0.870f,1.768f}, {141809,-1.011f,1.485f}, {141925,-1.244f,1.131f}, {142042,-1.110f,2.616f}, {142163,-1.499f,0.141f}, {142279,-1.513f,2.475f}, {142399,-1.860f,-1.061f}, {142518,-1.874f,2.475f}, {142630,-1.563f,7.637f}, {142750,-2.397f,-5.233f}}
  };
  const int onset[]={40950,72852,142518};
  for(int trial=0;trial<3;trial++) {
    TransferControl c;
    int triggered=0;
    for(int i=1;i<16 && !triggered;i++) {
      const Reading &a=data[trial][i-1], &b=data[trial][i];
      for(int j=1;j<=10;j++) {
        float f=j*.1f;
        if(c.warningAt((b.ms-a.ms)*.0001f,trial==1?.6f:.7f,
            a.tip+f*(b.tip-a.tip),a.rate+f*(b.rate-a.rate),true)) {
          triggered=a.ms+int(f*(b.ms-a.ms)); break;
        }
      }
    }
    printf("trace %d warning %d ms before first logged BL correction\n",trial+1,onset[trial]-triggered);
    assert(triggered && triggered<onset[trial]);
  }
  TransferControl c;
  for(int i=0;i<300;i++) {
    assert(!c.warningAt(.01f,.6f,.45f,0,true));
    assert(!c.warningAt(.01f,.6f,1.1f,-6,true));
    c.update(.01f,.6f,1,0,true,false);
  }
  assert(c.bias[1]>0 && c.bias[1]<=.85f && c.bias[0]==-.15f && c.bias[2]==-.50f);
  c.resetTrial(); assert(c.applied==0 && c.bias[1]>0);
  c.replay=true; g_balShift=1;
  assert(c.update(.01f,.54f,1,0,false,true)>0);
  assert(c.update(.01f,.54f,-1,0,false,true)==0);
  freshBoard(); demoStart(15,0); resetStance();
  g_balP0=g_balR0=gx=gy=0; g_balLift=.7f; supportStage=1;
  for(unsigned long t=10;t<700;t+=10) {
    filteredRoll=t<350?-3.6f:3.6f; filteredPitch=-filteredRoll;
    balImuMs=g_now=t; assert(balanceControl(t));
  }
  assert(balFailureSide==-1);
  puts("local learning, bounded recovery and first-catch direction passed");
}

static void momentumChecks() {
  freshBoard(); demoStart(15,0);
  balGate=3; supportStage=1; g_balLift=.60f;
  unsigned long t=10;
  advanceLift(t,.01f,true,false,0);
  float first=g_balLift-.60f;
  for(;t<4000 && g_balLift<.70f;t+=10) advanceLift(t,.01f,true,false,0);
  assert(g_balLift==.70f && !passed70);
  for(int i=0;i<120;i++) advanceLift(t+=10,.01f,true,false,0);
  advanceLift(t+=10,.01f,false,false,0);
  assert(!balDwellMs && !passed70);
  for(int i=0;i<179;i++) advanceLift(t+=10,.01f,true,false,0);
  assert(!passed70 && g_balLift==.70f);
  advanceLift(t+=10,.01f,true,false,0);
  assert(passed70 && !balDwellMs && !pathLearn.mean.duration);
  advanceLift(t+=10,.01f,true,false,0);
  assert(g_balLift>.70f && g_balLift-.70f<first*.8f);
  pathLearn.returning=2;
  for(int i=0;i<60 && pathLearn.returning;i++) advanceLift(t+=10,.01f,true,false,0);
  assert(!passed70 && balGate==2);
  for(int k=0;k<2;k++) {
    demoStart(15,0);
    auto &m=catchTuning;
    // Opposite contacts as recorded in the two 112806 sessions.
    m.observe(100,.77f,k?0.f:.99f,k?1.f:0.f,false);
    assert(m.side==k);
    assert(m.damping(1,7)==0 && m.damping(1,-7)>.30f);
    m.observe(1200,.60f,.94f,1.f,false);
    assert(m.gain[k]>.40f && m.gain[1-k]==.32f);
    m.observe(1300,.60f,1,1,false);
    assert(m.gain[k]<.43f);
    resetStance();
    m.observe(2000,.76f,k?0.f:.65f,k?.65f:0.f,false);
    m.observe(3700,.60f,0,0,true);
    m.observe(4250,.60f,0,0,true);
    assert(m.proven[k]==m.gain[k] && m.proven[k]>.40f);
    for(int i=0;i<10;i++) {
      resetStance();
      m.observe(5000,.75f,k?0:1,k?1:0,false);
      m.observe(5800,.60f,1,1,false);
    }
    assert(m.gain[k]<=.62f);
  }
  puts("70% pause restart, slower climb, per-side damping and bounded learning passed");
}

static void upperRecoveryChecks() {
  for(int scenario=0;scenario<4;scenario++) {
    freshBoard(); demoStart(15,0);
    bool injected=false, backed=false, rechecked=false;
    float legs[8];
    for(unsigned long t=10;t<95000;t+=10) {
      filteredPitch=filteredRoll=gx=gy=0;
      // A control iteration can span a millisecond boundary.
      balImuMs=t; g_now=t+1;
      if(scenario==1 && !injected && supportStage==1 && supportSide==1 && t-supportStart>360) {
        g_dab[1]=.09f; injected=true;
      }
      if(scenario==2 && !injected && balGate==2 && g_balLift>=.59f) {
        g_dab[0]=.16f; balStallMs=360; balCatchMs=360; balCatchMark=.16f; injected=true;
      }
      if(scenario==3 && !injected && supportStage==1 && supportSide==0 && t-supportStart>360) {
        filteredPitch=filteredRoll=1.15f; injected=true;
      }
      demoUpdate(t,legs);
      if(injected && pathLearn.returning) {
        assert(pathLearn.returning==(scenario==1 ? 2 : 1));
        assert(!supportPulse && !supportReject);
        backed=true;
      }
      if(backed && supportStage==1 && supportSide==0) rechecked=true;
      if(scenario==3 && supportReject) break;
      if(g_demoDone) break;
    }
    if(scenario==3) assert(injected && supportReject && !backed);
    else {
      assert(g_demoDone && !balRetries && g_balHoldMs>=10000);
      if(scenario) assert(injected && backed && rechecked);
    }
  }
  for(int persistent=0;persistent<2;persistent++) {
    resetSupport(); supportStage=1; g_balLift=.78f;
    balTipRate=balLineRate=0;
    for(unsigned long t=0;t<=1500;t+=10) {
      balImuMs=t;
      float displacement=t>=300 && (persistent || t<980) ? .68f : 0;
      checkSupport(t,true,true,0,displacement);
      if(supportReject || supportSide==1) break;
    }
    if(persistent) assert(supportReject && !supportPulse);
    else assert(!supportReject && supportSide==1);
  }
  freshBoard(); demoStart(15,0);
  rememberFooting(1,-4); rememberFooting(2,0); rememberFooting(1,-6);
  assert(provenGate==2 && provenTrim==0);
  pathLearn.saved.point[1]={};
  pathLearn.saved.point[1].duration=2000;
  pathLearn.saved.point[1].sole=-2;
  demoStart(15,0);
  assert(soleTarget==-2 && !solePassed && !soleTrim);
  puts("clock drift, upper recheck, shallow return, hard reject and saved footing passed");
}

static void landingChecks() {
  // FR landing from balance_20261213_111011.csv. Approximate touchdown at
  // 60442 ms. Interpolate the logged data for the 100 Hz control test.
  const float trace[][5]={{0,-1.26f,-.03f,1.9f,-.2f},{108,-1.01f,-.27f,.1f,.4f},
    {221,-.81f,-.30f,.9f,.1f},{334,-.63f,-.37f,.1f,-.4f},
    {446,-.66f,-.44f,.7f,.1f},{563,-.65f,-.42f,.4f,.1f}};
  LandingCheck check;
  float typical=550,oldPeak=0;
  for(int t=0,i=0;t<=560;t+=10) {
    while(t>trace[i+1][0]) ++i;
    auto interp=[&](int k) {
      return trace[i][k]+(trace[i+1][k]-trace[i][k])*(t-trace[i][0])/(trace[i+1][0]-trace[i][0]);
    };
    const float pitch=interp(1)+.33f,roll=interp(2)+.747f;
    if(t>=60 && t<=220) oldPeak=max(oldPeak,hypotf(pitch,roll));
    if(check.update(t,pitch,roll,hypotf(interp(3),interp(4)),typical)) break;
  }
  assert(oldPeak>.95f && check.settled && check.elapsed>=400 && check.residual<.8f);
  printf("FR replay old peak %.2f, final %.2f at %lu ms\n",oldPeak,check.residual,check.elapsed);
  for(int test=0;test<5;test++) {
    check.reset(); typical=550;
    for(int t=0;t<=1800;t+=10) {
      float x=test==0 ? .0013f*t : test==1 ? 1.1f : test==2 ? 0 :
              test==3 ? max(0.f,1.8f-.002f*t) : .1f;
      if(check.update(t,x,0,test==2 ? 8.f : 0.f,typical)) break;
    }
    if(test<3) assert(!check.settled && typical==550 && check.elapsed>=1200);
    if(test==3) assert(check.settled && typical>550 && check.elapsed>=900);
    if(test==4) assert(check.settled && typical<550);
  }
  check.reset();
  for(int t=0;t<=1200;t+=100) check.update(t,0,0,0,typical);
  assert(!check.settled);
  SoleResponse fast={}, slow={};
  fast.recoveryMs=400; slow.recoveryMs=900;
  assert(fast.quality()<slow.quality());
}

static void rankedFooting() {
  // Asymmetric, repeatable shifts at every trim. Mean pitch never passes 0.30.
  for(int trial=0;trial<3;trial++) {
    freshBoard(); demoStart(15,0);
    float legs[8]; memcpy(legs,STANDING_POSITION,sizeof(legs));
    bool sawBest=false, loaded=false;
    unsigned long first=0;
    for(unsigned long t=10;t<55000;t+=10) {
      const float fr=(35-legs[2])/11, bl=(legs[4]-145)/11;
      const float extra=.025f*fabsf(soleTarget-2);
      bool reject=trial==2 || (trial==1 && soleRanked && soleTarget==2);
      filteredPitch=g_demoStep==BA_SOLE ? fr*(-1.35f-extra)+bl*.35f : 0;
      filteredRoll=g_demoStep==BA_SOLE ? fr*(.45f+extra*4)-bl*.70f : 0;
      gx=(reject && soleLift>.5f)?24:0; gy=0;
      balImuMs=g_now=t;
      demoUpdate(t,legs);
      if(soleRanked && !sawBest) {
        printf("picked %d at %lu transfer %f\n", soleTarget,t,soleTransfer);
        assert(soleTarget==2 && t>24000 && !solePassed);
        assert(fabsf(soleTransfer+.85f)<.15f);
        sawBest=true;
      }
      if(g_demoStep==BA_LIFT) {
        assert(soleRanked && solePassed && trial!=2);
        assert(trial==0 ? soleTarget==2 : soleTarget!=2);
        if(g_balLift>=.18f && !first) first=t;
        if(g_balLift>.181f) {
          assert(first && t-first>=1490); loaded=true; break;
        }
      }
    }
    assert(loaded==(trial!=2));
  }
  puts("ranked sweep, natural transfer, alternate retest, partial load and rejection passed");
}

// Send a real firmware capture through the USB packet encoder for Python tests.
static void captureFixture(const char *file) {
  FILE *out=fopen(file,"wb"); assert(out);
  freshBoard(); demoStart(15,0);
  float legs[8]; uint32_t cursor=0;
  balanceLog.reading=true;
  for(unsigned long t=10;t<60000;t+=10) {
    filteredRoll=filteredPitch=gx=gy=0; balImuMs=g_now=t;
    demoUpdate(t,legs);
    recordBalanceFrame(t,!g_demoDone,legs);
    if((t>22000 && t%20==0) || g_demoDone) {
      uint8_t buf[216]; int n=balanceLog.read(cursor,buf,t);
      uint32_t first; memcpy(&first,buf,4);
      cursor=first+(n-8)/52;
      fputc(n,out); fwrite(buf,1,n,out);
    }
    if(g_demoDone) break;
  }
  assert(g_demoDone && balanceLog.head==cursor);
  fclose(out);
}

int main(int argc,char **argv) {
  if(argc==2) {captureFixture(argv[1]); return 0;}
  {
    static BalanceLog log;
    BalanceSample row={};
    for(uint32_t t=0;t<=125000;t+=10) if(log.due(t,t<125000)) {
      row.ms=t; row.pitch=-235; row.attempt=3; row.state=log.active?16:255; log.add(row);
    }
    assert(log.count==1024 && log.head==1251 && log.pending);
    log.flush(125500); assert(!archiveN);
    log.flush(127000); assert(archiveN && !log.pending);
    log.archive={}; log.load(); assert(log.archive.n==60);
    uint8_t buf[224]; assert(log.summary(0,buf)==211 && buf[0]==60);
    assert(log.archive.data[0].state==255 && log.archive.data[1].pitch==-23);
    archiveBuf[15]^=1; log.load(); assert(!log.archive.n);
  }
  relevelChecks();
  faultChecks();
  transferChecks();
  momentumChecks();
  upperRecoveryChecks();
  landingChecks();
  rankedFooting();
  profileRecovery();
  rejectCancellation();
  soleTest(0,1); soleTest(3,1); soleTest(-3,1);
  soleTest(1,-1); soleTest(0,1,true); soleFault();
  riskLimits();
  stagedLift(1); stagedLift(-1);
  sameHeight(1); sameHeight(-1);
  doubleCatch(1); doubleCatch(-1);
  responseChecks();
  supportTest(0,-1,0);
  supportTest(1,1,0);
  supportTest(0,1,1);
  supportTest(1,-1,1);
  supportTest(0,-1,0,true);
  memoryTest();
  freshBoard();
  fixedEdge(1,1); fixedEdge(1,0); fixedEdge(-1,2); fixedEdge(-1,0);
  freshBoard();
  crookedEntry();
  freshBoard(); repeatedCatches(1);
  freshBoard(); repeatedCatches(-1);
  freshBoard(); stalledLift();
  replay(1); replay(-1);
  for (float offset : {-15.f,0.f,20.f}) {
    freshBoard(); COM_OFF = offset;
    balanceTest(14,18);
    freshBoard(); COM_OFF = offset;
    balanceTest(34,38);
  }
  for (int sign : {-1,1}) {
    freshBoard(); demoStart(15,0); resetStance();
    g_balLift=1; g_balLastMs=100;
    g_dab[0]=g_dab[1]=0;
    gx=gy=0;
    filteredRoll=0.7071f*sign; filteredPitch=-filteredRoll;
    g_balP0=g_balR0=0;
    for (balImuMs=110;balImuMs<=500;balImuMs+=10)
      assert(balanceControl(balImuMs));
    assert(sign*balSwing < -3 && sign*g_balShift > 0);
    assert(!balanceControl(balImuMs+130));
    filteredRoll=filteredPitch=16*sign;
    assert(!balanceControl(balImuMs));
  }
  resetStance();
  for(int i=0;i<190;i++) tuneSpacing(.01f,balTesting?.3f:1.f,true,0);
  assert(balBest==1);
  for(int i=0;i<190;i++) tuneSpacing(.01f,balTesting?1.2f:1.f,true,0);
  assert(balBest==1 && balDirection==-1);
  for(int i=0;i<100;i++) tuneSpacing(.01f,1,true,0);
  assert(balTesting);
  tuneSpacing(.01f,1,false,0);
  assert(!balTesting && balTrial==balBest);
  puts("balance checks passed");
}
