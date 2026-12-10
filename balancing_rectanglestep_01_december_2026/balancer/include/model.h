#pragma once
#include <math.h>
#include <stdint.h>

namespace model {
constexpr float PI_F = 3.14159265358979323846f;
constexpr float DIAMETER_M = 0.063119f;
constexpr int FULL_STEPS = 200, MICROSTEPS = 8;
constexpr uint32_t COMPAT = 27020001; // BMI270, XYZ forward/left/up, 200Hz, 2g/250dps
struct Calibration {
  uint32_t version = 1, compat = COMPAT;
  float gx = 0, gy = 0, gz = 0; // gyro bias, deg/s
  float ax = 0, ay = 0, az = 0; // upright gravity vector, m/s^2
};
inline bool valid(const Calibration &c) {
  if (c.version != 1 || c.compat != COMPAT) return false;
  const float v[] = {c.gx,c.gy,c.gz,c.ax,c.ay,c.az};
  for (float x:v) if (!isfinite(x)) return false;
  float n = sqrtf(c.ax*c.ax+c.ay*c.ay+c.az*c.az);
  return fabsf(c.gx)<10 && fabsf(c.gy)<10 && fabsf(c.gz)<10 &&
         n>9.0f && n<10.6f && c.az/n>0.85f;
}
struct Settings {
  float kp=25, ki=0, kd=1.2f; // acceleration output: m/s^2 per rad, rad*s, rad/s
  float speed=0.6f, accel=5, fall=20, window=4, tau=0.5f, derivativeTau=0.025f;
};
inline bool valid(const Settings &s) {
  const float v[]={s.kp,s.ki,s.kd,s.speed,s.accel,s.fall,s.window,s.tau,s.derivativeTau};
  for(float x:v) if(!isfinite(x)) return false;
  return s.kp>=0&&s.kp<=200&&s.ki>=0&&s.ki<=50&&s.kd>=0&&s.kd<=20&&
    s.speed>=0.02f&&s.speed<=1.0f&&s.accel>=0.1f&&s.accel<=10&&
    s.window>=1&&s.window<=8&&s.fall>=10&&s.fall<=35&&s.window<s.fall&&
    s.tau>=0.05f&&s.tau<=2&&s.derivativeTau>=0.005f&&s.derivativeTau<=0.2f;
}
inline float clamp(float x,float lo,float hi){return fminf(hi,fmaxf(lo,x));}
inline float rpm(float velocity){return velocity*60/(PI_F*DIAMETER_M);}
inline float hz(float velocity){return velocity*(FULL_STEPS*MICROSTEPS)/(PI_F*DIAMETER_M);}
inline float accelPitch(float ax,float ay,float az){return atan2f(-ax,sqrtf(ay*ay+az*az));}
inline float reference(const Calibration &c){return accelPitch(c.ax,c.ay,c.az);}
inline bool armAllowed(bool calibrationMode,bool calibrated,bool healthy,bool timerOK,
                       bool pending,uint32_t sampleAge,uint32_t hostAge,float errorDeg,
                       const Settings &s){
  return !calibrationMode&&calibrated&&healthy&&timerOK&&!pending&&
    sampleAge<=15000&&hostAge<=750000&&isfinite(errorDeg)&&fabsf(errorDeg)<=s.window;
}
// Effective Y rotation axis, projected perpendicular to calibrated gravity.
// Handles small roll mounting errors without deleting the gravity vector.
inline float pitchRate(const Calibration &c,float gx,float gy,float gz){
  float n=sqrtf(c.ax*c.ax+c.ay*c.ay+c.az*c.az);
  float x=c.ax/n,y=c.ay/n,z=c.az/n;
  float norm=sqrtf(1-y*y);
  return ((gx-c.gx)*(-y*x)+(gy-c.gy)*(1-y*y)+(gz-c.gz)*(-y*z))/norm*PI_F/180;
}
struct Controller {
  float integral=0, rate=0, velocity=0, acceleration=0;
  void reset(){integral=rate=velocity=acceleration=0;}
  float update(float error,float measuredRate,float dt,const Settings &s){
    rate += dt/(s.derivativeTau+dt)*(measuredRate-rate);
    float candidate=integral+error*dt;
    float raw=s.kp*error+s.ki*candidate+s.kd*rate;
    // Account for both acceleration and velocity saturation in anti-windup.
    bool saturated=fabsf(raw)>s.accel || (velocity>=s.speed&&raw>0) ||
                   (velocity<=-s.speed&&raw<0);
    if(!saturated || raw*error<0) integral=clamp(candidate,-2,2);
    acceleration=clamp(s.kp*error+s.ki*integral+s.kd*rate,-s.accel,s.accel);
    velocity=clamp(velocity+acceleration*dt,-s.speed,s.speed);
    return velocity;
  }
};
}

