#pragma once
// Three local estimates of the command needed to counter recurring tip.
// Positive shift commands counter FR tip, negative shift counters BL.
// Initial BL preference comes from the three failed climbs in 113650.
struct TransferControl {
  float bias[3]={-.15f,-.35f,-.50f};
  float applied=0, warning=0, trend=0, drift=0;
  bool initialized=false;
  int direction=0;
  unsigned long catchAt=0;
  bool tracking=false, replay=false;
  void resetTrial() {
    applied=warning=drift=0; initialized=false;
    direction=0;
    tracking=replay=false;
  }
  void observeCatch(unsigned long now) {
    // An opposite touchdown within a single recovery is not another vote.
    tracking=true; catchAt=now;
  }
  bool warningAt(float dt,float lift,float tip,float rate,bool eligible) {
    if(!eligible || lift<.50f || lift>.75f) {
      warning=0; initialized=false; return false;
    }
    if(!initialized) { trend=tip; initialized=true; }
    const float slope=(tip-trend)/(.20f+dt);
    trend+=slope*dt;
    // A sustained outward change in measured tilt can precede a gyro spike.
    const float outward=tip>0 ? max(rate,slope) : min(rate,slope);
    const float forecast=tip+.22f*demoClamp(outward,-4,4);
    if(tip*outward<=0 || fabsf(outward)<.35f || fabsf(tip)<.72f ||
       fabsf(forecast)<1.25f || tip*rate < -5.f) {
      warning=0; return false;
    }
    if(direction*tip<0) warning=0;
    direction=tip>0?1:-1;
    warning+=dt;
    return warning>=.10f;
  }
  // A slow same-direction lean at the 70% pause can evade the rate
  // predictor. Accumulate only while it remains outside the quiet band.
  bool drifting(float dt,float tip,float rate,bool active) {
    if(!active || fabsf(tip)<.85f || tip*rate < -2.f) { drift=0; return false; }
    if(drift*tip<0) drift=0;
    drift+=tip>0 ? dt : -dt;
    return fabsf(drift)>=.45f && fabsf(tip)>1.05f;
  }
  float update(float dt,float lift,float tip,float rate,bool learn,bool returning) {
    float target=0;
    if(!returning) {
      const float x=demoClamp((lift-.50f)*10,0,2);
      const int i=x<1?0:1;
      const float f=demoSmooth(x-i);
      if(learn && lift>=.50f && lift<=.71f && fabsf(rate)<4 && fabsf(tip)<1.8f) {
        // Only use quiet, unloaded observations. Unlearn a wrong prior.
        const float correction=dt*(.34f*demoClamp(tip,-1,1));
        bias[i]=demoClamp(bias[i]+(1-f)*correction,-.85f,.85f);
        bias[i+1]=demoClamp(bias[i+1]+f*correction,-.85f,.85f);
      }
      const float envelope=demoSmooth((lift-.43f)/.07f)*demoSmooth((.78f-lift)/.08f);
      target=BAL_SHIFT_SIGN*envelope*((1-f)*bias[i]+f*bias[i+1]);
      if(target*BAL_SHIFT_SIGN*tip<0) target*=1-demoSmooth(fabsf(tip)/.8f);
    } else if(replay && tip>0 && rate>=-4) {
      // Session 113650, attempt 3, FR return at +2 sole trim.
      // Interpolate observed shift commands by descent height, with
      // live feedback retaining authority over the absolute stance.
      const float x=demoClamp((.60f-lift)*5,0,1);
      const float reference=x<.30f ? 1.65f+.32f*x/.30f :
                            1.97f-.56f*(x-.30f)/.70f;
      target=demoClamp(.35f*(reference-g_balShift),-.30f,.30f)*demoSmooth(tip/.6f);
    }
    applied+=demoClamp(target-applied,-2.f*dt,2.f*dt);
    return applied;
  }
};
static TransferControl transfer;
