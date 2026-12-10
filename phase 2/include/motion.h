#pragma once
#include "model.h"
namespace model {
// Rest-to-rest quintic reference. Distance is estimated from issued STEP
// pulses, not encoders. The balance controller remains the only wheel output.
struct Travel {
  bool active=false,failed=false;
  float goal=0,duration=0,time=0,settled=0;
  float referencePosition=0,referenceVelocity=0,referenceAcceleration=0;
  float lean=0,leanRate=0,feedbackAcceleration=0;
  const char *state="idle";
  void cancel(){
    active=false;failed=false;lean=leanRate=feedbackAcceleration=0;
    state="cancelled";
  }
  bool start(float metres,float maxSpeed=.03f,float maxAcceleration=.03f){
    if(active||!isfinite(metres)||fabsf(metres)<.01f||fabsf(metres)>.5f||!isfinite(maxSpeed)||maxSpeed<=0||!isfinite(maxAcceleration)||maxAcceleration<=0)return false;
    *this=Travel{};active=true;goal=metres;state="accelerating";
    duration=fmaxf(3,fmaxf(1.875f*fabsf(goal)/maxSpeed,sqrtf(5.78f*fabsf(goal)/maxAcceleration)));
    return true;
  }
  void update(float dt,float position,float velocity,float pitchError,float pitchRate){
    if(!active)return;
    if(!isfinite(dt)||dt<=0||dt>.015f||!isfinite(position)||!isfinite(velocity)){
      cancel();failed=true;state="invalid motion data";return;
    }
    time+=dt;float q=clamp(time/duration,0,1),q2=q*q,q3=q2*q,q4=q3*q,q5=q4*q;
    referencePosition=goal*(10*q3-15*q4+6*q5);
    referenceVelocity=goal/duration*(30*q2-60*q3+30*q4);
    referenceAcceleration=goal/(duration*duration)*(60*q-180*q2+120*q3);
    float jerk=goal/(duration*duration*duration)*(60-360*q+360*q2);
    if(time>=duration){
      referencePosition=goal;referenceVelocity=referenceAcceleration=jerk=0;state="settling";
    }else state=q<.5f?"accelerating":"braking";
    lean=atan2f(referenceAcceleration,GRAVITY_MPS2);
    leanRate=(jerk/GRAVITY_MPS2)/(1+powf(referenceAcceleration/GRAVITY_MPS2,2));
    // Inverted-pendulum sign convention: move under COM first to brake.
    feedbackAcceleration=referenceAcceleration+2*(velocity-referenceVelocity)+(position-referencePosition);
    if(time>=duration&&fabsf(position-goal)<.003f&&fabsf(velocity)<.005f&&
       fabsf(pitchError)<PI_F/180&&fabsf(pitchRate)<5*PI_F/180)settled+=dt;
    else settled=0;
    if(settled>=.4f){active=false;state="complete";lean=leanRate=feedbackAcceleration=0;}
    else if(time>duration+15){cancel();failed=true;state="move timeout";}
  }
};
}
