#include "../include/model.h"
#include <assert.h>
#include <stdio.h>
using namespace model;
int main(){
  Calibration c;c.az=9.80665f;
  assert(valid(c));c.version=2;assert(!valid(c));c.version=1;
  c.az=NAN;assert(!valid(c));c.az=9.80665f;c.ax=9;assert(!valid(c));c.ax=0;
  c.gy=1.25f;assert(fabsf(pitchRate(c,0,1.25f,0))<1e-6f);
  assert(pitchRate(c,0,11.25f,0)>0);
  assert(accelPitch(-1,0,9.7f)>0); // nose-forward lean -> positive pitch
  c.ax=-1;c.az=9.7f;assert(reference(c)>0);
  assert(fabsf(rpm(PI_F*DIAMETER_M)-60)<.001f);
  assert(fabsf(hz(PI_F*DIAMETER_M)-1600)<.01f);
  Settings s;assert(valid(s));s.window=25;assert(!valid(s));s=Settings{};
  assert(armAllowed(false,true,true,true,false,1000,1000,0,s));
  assert(!armAllowed(true,true,true,true,false,1000,1000,0,s));
  assert(!armAllowed(false,false,true,true,false,1000,1000,0,s));
  assert(!armAllowed(false,true,false,true,false,1000,1000,0,s));
  assert(!armAllowed(false,true,true,false,false,1000,1000,0,s));
  assert(!armAllowed(false,true,true,true,true,1000,1000,0,s));
  assert(!armAllowed(false,true,true,true,false,16000,1000,0,s));
  assert(!armAllowed(false,true,true,true,false,1000,751000,0,s));
  assert(!armAllowed(false,true,true,true,false,1000,1000,5,s));
  assert(!armAllowed(false,true,true,true,false,1000,1000,NAN,s));
  s.ki=4;Controller controller;
  assert(controller.update(.05f,0,.005f,s)>0); // forward lean -> wheels forward
  controller.reset();assert(controller.update(-.05f,0,.005f,s)<0);
  for(int i=0;i<10000;i++)controller.update(1,0,.005f,s);
  assert(fabsf(controller.velocity)<=s.speed&&fabsf(controller.acceleration)<=s.accel);
  assert(fabsf(controller.integral)<.1f); // saturation must not wind up
  controller.reset();assert(controller.velocity==0&&controller.integral==0&&controller.rate==0);
  // Reversal must respect acceleration bound, decelerating through zero.
  controller.velocity=.2f;float previous=controller.velocity;bool crossed=false;
  for(int i=0;i<200;i++){
    float velocity=controller.update(-.05f,0,.005f,s);
    assert(fabsf(velocity-previous)<=s.accel*.005f+1e-6f);
    if(previous>=0&&velocity<0)crossed=true;previous=velocity;
  }
  assert(crossed);
  puts("model checks passed: calibration, signs, units, saturation, anti-windup, reset, reversal");
}

