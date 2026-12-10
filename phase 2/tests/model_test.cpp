#include "../include/model.h"
#define model rectangular_reference
#include "../../balancing_rectanglestep_01_december_2026/balancer/include/model.h"
#undef model
#include <assert.h>
#include <stdio.h>
using namespace model;
int main(){
  Calibration c;c.az=9.80665f;
  assert(fabsf(targetPitch(c)*180/PI_F-5.5f)<1e-5f);
  assert(valid(c));c.version=2;assert(!valid(c));c.version=1;
  c.az=NAN;assert(!valid(c));c.az=9.80665f;c.ax=9;assert(!valid(c));c.ax=0;
  c.gx=1.25f;assert(fabsf(pitchRate(c,1.25f,0,0))<1e-6f);
  assert(pitchRate(c,-8.75f,0,0)>0);
  assert(accelPitch(0,-1,9.7f)>0); // nose-forward lean -> positive pitch
  c.ay=-1;c.az=9.7f;assert(reference(c)>0);
  assert(fabsf(rpm(PI_F*DIAMETER_M)-60)<.001f);
  assert(fabsf(hz(PI_F*DIAMETER_M)-1600)<.01f);
  assert(fabsf(DIAMETER_M-.06985f)<1e-7f);
  assert(fabsf(hz(.1f)-729.074f)<.1f);
  c.compat=27020001;assert(!valid(c));c.compat=COMPAT;
  assert(RIGHT_SERVO_PIN==18&&LEFT_SERVO_PIN==19&&SHARED_ENABLE==33);
  assert(RIGHT_CENTER_US==1500&&LEFT_CENTER_US==1500);
  assert(wheelHz(0,0,0,150)==150&&wheelHz(0,1,0,150)==0);
  assert(wheelHz(0,0,1,-150)==0&&wheelHz(0,1,1,-150)==-150);
  assert(wheelHz(123,0,-1,0)==123&&wheelHz(123,1,-1,0)==123);
  assert(!testAllowed(0,INT32_MIN,true,true,false,1000,1000));
  assert(testAllowed(0,200,true,true,false,1000,1000));
  assert(!testAllowed(0,201,true,true,false,1000,1000));
  assert(!testAllowed(1,100,true,true,true,1000,1000));
  assert(!testAllowed(1,100,true,true,false,16000,1000));
  assert(!testAllowed(1,100,true,true,false,1000,750001));
  Directions d;assert(valid(d)&&d.left==0&&d.right==1);d.left=2;assert(!valid(d));
  assert(servoPwmValid(4915,4915,49)&&servoPwmValid(4915,4915,50));
  assert(servoPwmValid(4915,4915,51));
  assert(!servoPwmValid(0,4915,50)&&!servoPwmValid(4915,4915,0));
  assert(!servoPwmValid(4915,4915,48)&&!servoPwmValid(4915,4915,52));
  Settings fallBoundary;fallBoundary.fall=50;assert(valid(fallBoundary));
  fallBoundary.fall=50.01f;assert(!valid(fallBoundary));
  Settings s;assert(valid(s));s.window=25;assert(!valid(s));s=Settings{};
  assert(armAllowed(false,true,true,true,false,1000,1000,0,s));
  assert(!armAllowed(true,true,true,true,false,1000,1000,0,s));
  assert(!armAllowed(false,false,true,true,false,1000,1000,0,s));
  assert(!armAllowed(false,true,false,true,false,1000,1000,0,s));
  assert(!armAllowed(false,true,true,false,false,1000,1000,0,s));
  assert(!armAllowed(false,true,true,true,true,1000,1000,0,s));
  assert(!armAllowed(false,true,true,true,false,16000,1000,0,s));
  assert(!armAllowed(false,true,true,true,false,1000,751000,0,s));
  assert(!armAllowed(false,true,true,true,false,1000,1000,8.01f,s));
  assert(!armAllowed(false,true,true,true,false,1000,1000,NAN,s));
  Controller controller;
  assert(controller.update(.01f,0,.005f,s)>0);
  controller.reset();assert(controller.update(-.01f,0,.005f,s)<0);
  controller.reset();assert(controller.update(0,0,.005f,s)==0);
  float previous=0;
  for(int i=0;i<10000;i++){
    float v=controller.update(.2f,0,.005f,s);
    assert(fabsf(v)<=s.speed+1e-6f);
    assert(fabsf(v-previous)<=s.accel*.005f+1e-6f);previous=v;
  }
  assert(controller.saturated);
  controller.reset();assert(controller.velocity==0&&controller.rate==0);
  assert(controller.update(NAN,0,.005f,s)==0);
  assert(controller.update(0,0,0,s)==0);
  assert(fabsf(COM_AXLE_M-.1143f)<1e-6f);
  assert(s.kp==2&&s.window==8&&s.fall==29&&fabsf(s.kd-1.609969f)<1e-5f);
  assert(armAllowed(false,true,true,true,false,1000,1000,8,s));
  assert(armAllowed(false,true,true,true,false,1000,1000,-8,s));
  assert(!armAllowed(false,true,true,true,false,1000,1000,-8.01f,s));
  // Kp is acceleration per RADIAN: a ten-degree error gives 0.349066 m/s^2.
  controller.reset();controller.update(10*PI_F/180,0,.005f,s);
  assert(fabsf(controller.pTerm-.34906585f)<1e-6f);
  // Demonstrate the reported behavior in the actual old code: Ki=0 does
  // not stop a small constant pitch bias from accumulating wheel velocity.
  rectangular_reference::Settings original;
  original.kp=10;original.ki=0;original.kd=.7f;
  rectangular_reference::Controller oldController;
  for(int i=0;i<1000;i++)oldController.update(-.17f*PI_F/180,0,.005f,original);
  assert(oldController.velocity<-.14f);
  float oldVelocity=oldController.velocity;
  oldController.update(0,0,.005f,original);
  assert(oldController.velocity==oldVelocity); // zero error preserves speed

  // The PD path retains the old zero-Ki acceleration behavior.
  Settings pd=s;
  original.kp=pd.kp;original.ki=0;original.kd=pd.kd;
  original.speed=pd.speed;original.accel=pd.accel;original.derivativeTau=pd.derivativeTau;
  oldController.reset();controller.reset();
  for(int i=0;i<1000;i++){
    float error=.004f*sinf(i*.13f),gyro=.02f*cosf(i*.13f),dt=(i%2)?.004f:.006f;
    assert(fabsf(controller.update(error,gyro,dt,pd)-oldController.update(error,gyro,dt,original))<2e-6f);
  }
  // Residual commanded speed must not introduce braking/return acceleration.
  controller.reset();controller.velocity=.1f;
  assert(fabsf(controller.update(0,0,.005f,s)-.1f)<1e-6f);
  assert(controller.requestedAcceleration==0&&controller.acceleration==0);
  controller.update(.01f,.03f,.005f,s);
  assert(fabsf(controller.pTerm-.02f)<1e-6f);
  assert(fabsf(controller.requestedAcceleration-(controller.pTerm+controller.dTerm))<1e-6f);
  controller.reset();assert(controller.requestedAcceleration==0);
  // Preserve previously saved gains/limits while dropping Kv/Kx from the layout.
  PreviousSettings previousSettings={17,.9f,2,1,.2f,2.5f,29,8,.5f,.02f};
  Settings migrated=balanceSettings(previousSettings);
  assert(valid(previousSettings)&&valid(migrated));
  assert(migrated.kp==17&&migrated.kd==.9f&&migrated.speed==.2f&&migrated.accel==2.5f);
  assert(migrated.fall==29&&migrated.window==8&&migrated.tau==.5f&&migrated.derivativeTau==.02f);
  previousSettings.kp=NAN;assert(!valid(previousSettings));
  // Tilt/rate projection still matches the rectangular source after axis conversion.
  Calibration current;current.ax=.2f;current.ay=-.3f;current.az=9.8f;
  rectangular_reference::Calibration old;
  old.ax=current.ay;old.ay=-current.ax;old.az=current.az;
  assert(fabsf(reference(current)-rectangular_reference::reference(old))<1e-6f);
  assert(fabsf(pitchRate(current,3,4,5)-rectangular_reference::pitchRate(old,4,-3,5))<1e-6f);

  // Pitch-only balance at the earlier model reference Kp=25. No position
  // or zero-velocity objective: residual wheel motion is deliberately allowed.
  const float heights[]={COM_AXLE_MIN_M,COM_AXLE_M,COM_AXLE_MAX_M};
  const float tilts[]={-.02f,.02f};const int delays[]={0,2};
  Settings plantSettings=s;plantSettings.kp=25;int trials=0;
  for(float h:heights)for(float initial:tilts)for(int delay:delays){
    controller.reset();float theta=initial,omega=0;
    float th[3]={theta,theta,theta},om[3]={0,0,0};int slot=0;
    for(int i=0;i<2000;i++){
      th[slot]=theta;om[slot]=omega;int delayed=(slot+1)%3;
      controller.update(delay?th[delayed]:theta,delay?om[delayed]:omega,.005f,plantSettings);
      float angularAcceleration=(GRAVITY_MPS2*sinf(theta)-controller.acceleration*cosf(theta))/h;
      omega+=angularAcceleration*.005f;theta+=omega*.005f;
      slot=(slot+1)%3;
      assert(isfinite(theta)&&fabsf(theta)<.05f&&!controller.saturated);
    }
    assert(fabsf(theta)<.001f&&fabsf(omega)<.005f);
    printf("ideal pitch-only passed h=%.5f delay=%d final_v=%.4f\n",h,delay*5,controller.velocity);
    trials++;
  }
  printf("model passed: PD equivalence; no speed/position return; settings migration; %d ideal pitch-only trials\n",trials);
}
