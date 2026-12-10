#include "../include/motion.h"
#include <assert.h>
#include <stdio.h>
using namespace model;
int main(){
  Travel plan;assert(!plan.start(0)&&!plan.start(.51f)&&!plan.start(NAN));
  assert(plan.start(.05f));assert(!plan.start(.1f));plan.cancel();assert(!plan.active);
  plan.start(.05f);
  for(int i=0;i<10000&&!plan.failed;i++)plan.update(.005f,0,0,0,0);
  assert(plan.failed&&!plan.active); // A nonresponding plant cannot report completion.
  const float starts[]={-.005f,0,.005f};
  const float distances[]={-.5f,-.2f,-.05f,-.01f,.01f,.05f,.2f,.5f},heights[]={.1016f,.1143f,.127f};
  int trials=0;
  for(float d:distances)for(float h:heights)for(int delay=0;delay<=2;delay+=2)for(float initialSpeed:starts){
    Travel move;move.start(d);Controller c;Settings s;s.kp=25;
    c.velocity=initialSpeed;
    float x=0,theta=0,omega=0,peak=0;
    float th[3]={},om[3]={};int slot=0;bool braked=false;
    for(int i=0;i<18000&&move.active;i++){
      th[slot]=theta;om[slot]=omega;int old=(slot+1)%3;
      float measuredTheta=delay?th[old]:theta,measuredRate=delay?om[old]:omega;
      // Quantize distance like the generated STEP-count estimate.
      float estimate=roundf(x*hz(1))/hz(1);
      move.update(.005f,estimate,c.velocity,measuredTheta,measuredRate);
      if(move.referenceAcceleration*d<0&&(estimate-d)*d<0)braked=true;
      float prev=c.velocity;
      c.update(measuredTheta-move.lean,measuredRate-move.leanRate,.005f,s,move.feedbackAcceleration);
      x+=(prev+c.velocity)*.0025f;
      omega+=(GRAVITY_MPS2*sinf(theta)-c.acceleration*cosf(theta))/h*.005f;
      theta+=omega*.005f;peak=fmaxf(peak,fabsf(theta));slot=(slot+1)%3;
      assert(fabsf(theta)<.05f&&!c.saturated);
      assert(fabsf(move.referenceVelocity)<=.0301f&&fabsf(move.referenceAcceleration)<=.0301f);
    }
    assert(!move.active&&!move.failed&&braked);
    assert(fabsf(x-d)<.004f&&fabsf(c.velocity)<.005f);
    // Completion releases travel feedback; the normal pitch loop stays live.
    assert(move.lean==0&&move.feedbackAcceleration==0);
    assert(s.kp==25&&s.kd==DEFAULT_KD);
    printf("travel ideal passed d=%.2f h=%.4f delay=%d error_mm=%.2f peak_pitch=%.3f\n",d,h,delay*5,(x-d)*1000,peak*180/PI_F);
    trials++;
  }
  printf("%d travel model trials passed; braking, completion, timeout and limits passed\n",trials);
}
