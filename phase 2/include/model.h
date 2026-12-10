#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

namespace model {
constexpr float PI_F = 3.14159265358979323846f;
constexpr float DIAMETER_M = 0.06985f;
constexpr int FULL_STEPS = 200, MICROSTEPS = 8;
constexpr uint32_t COMPAT = 27020002; // BMI270, XYZ right/forward/up, 200Hz, 2g/250dps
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
// User estimate measured above the axle, not above the floor.
constexpr float COM_AXLE_MIN_M=4.0f*0.0254f, COM_AXLE_MAX_M=5.0f*0.0254f;
constexpr float COM_AXLE_M=4.5f*0.0254f;
constexpr float GRAVITY_MPS2=9.80665f;
constexpr bool MANUAL_PITCH_TARGET_ENABLED=true;
constexpr float MANUAL_PITCH_TARGET_DEG=5.5f; // Positive = forward body lean.
// User-requested low starting Kp; not the previously model-validated balance gain.
// Damping retains the previous sqrt(h/h0) scaling with h0=2.5 in.
// Wheel diameter enters m/s -> STEP/s conversion, not acceleration gains.
constexpr float DEFAULT_KP=2.0f;
constexpr float DEFAULT_KD=1.2f*1.3416407865f; // sqrt(4.5/2.5)
struct Settings {
  // Body pitch balance only. No angle I, speed-return or position-hold loop.
  float kp=DEFAULT_KP, kd=DEFAULT_KD;
  float speed=0.35f, accel=3, fall=29, window=8, tau=0.5f, derivativeTau=0.005f;
};
inline bool valid(const Settings &s) {
  const float v[]={s.kp,s.kd,s.speed,s.accel,s.fall,s.window,s.tau,s.derivativeTau};
  for(float x:v) if(!isfinite(x)) return false;
  return s.kp>=0&&s.kp<=200&&s.kd>=0&&s.kd<=20&&
    s.speed>=0.02f&&s.speed<=1.0f&&s.accel>=0.1f&&s.accel<=10&&
    s.window>=1&&s.window<=8&&s.fall>=10&&s.fall<=50&&s.window<s.fall&&
    s.tau>=0.05f&&s.tau<=2&&s.derivativeTau>=0.005f&&s.derivativeTau<=0.2f;
}
// Previous saved layout. Retain the user's pitch/limit tuning when dropping
// the return terms; never reinterpret old fields as new gains.
struct PreviousSettings {
  float kp, kd, kv, kx, speed, accel, fall, window, tau, derivativeTau;
};
inline Settings balanceSettings(const PreviousSettings &p){
  Settings s;s.kp=p.kp;s.kd=p.kd;s.speed=p.speed;s.accel=p.accel;
  s.fall=p.fall;s.window=p.window;s.tau=p.tau;s.derivativeTau=p.derivativeTau;
  return s;
}
inline bool valid(const PreviousSettings &p){return valid(balanceSettings(p));}
// Original rectangular acceleration PID used the same Kp/Kd units but a
// different order/length. Migrate gains without restoring its angle-I term.
struct PreviousPIDSettings {
  float kp, ki, kd, speed, accel, fall, window, tau, derivativeTau;
};
inline Settings balanceSettings(const PreviousPIDSettings &p){
  Settings s;s.kp=p.kp;s.kd=p.kd;s.speed=p.speed;s.accel=p.accel;
  s.fall=p.fall;s.window=p.window;s.tau=p.tau;s.derivativeTau=p.derivativeTau;
  return s;
}
inline bool valid(const PreviousPIDSettings &p){return valid(balanceSettings(p));}
inline float clamp(float x,float lo,float hi){return fminf(hi,fmaxf(lo,x));}
inline float rpm(float velocity){return velocity*60/(PI_F*DIAMETER_M);}
inline float hz(float velocity){return velocity*(FULL_STEPS*MICROSTEPS)/(PI_F*DIAMETER_M);}
inline float accelPitch(float ax,float ay,float az){return atan2f(-ay,sqrtf(ax*ax+az*az));}
inline float reference(const Calibration &c){return accelPitch(c.ax,c.ay,c.az);}
inline float targetPitch(const Calibration &c){
  return MANUAL_PITCH_TARGET_ENABLED?MANUAL_PITCH_TARGET_DEG*PI_F/180:reference(c);
}
inline bool armAllowed(bool calibrationMode,bool calibrated,bool healthy,bool timerOK,
                       bool pending,uint32_t sampleAge,uint32_t hostAge,float errorDeg,
                       const Settings &s){
  return !calibrationMode&&calibrated&&healthy&&timerOK&&!pending&&
    sampleAge<=15000&&hostAge<=750000&&isfinite(errorDeg)&&fabsf(errorDeg)<=s.window;
}
// Negative X rotation axis, projected perpendicular to calibrated gravity.
// Handles small roll mounting errors without deleting the gravity vector.
inline float pitchRate(const Calibration &c,float gx,float gy,float gz){
  float n=sqrtf(c.ax*c.ax+c.ay*c.ay+c.az*c.az);
  float x=c.ax/n,y=c.ay/n,z=c.az/n;
  float norm=sqrtf(1-x*x);
  return -((gx-c.gx)*(1-x*x)+(gy-c.gy)*(-x*y)+(gz-c.gz)*(-x*z))/norm*PI_F/180;
}
constexpr int RIGHT_SERVO_PIN=18, LEFT_SERVO_PIN=19;
constexpr int RIGHT_CENTER_US=1500, LEFT_CENTER_US=1500;
constexpr int HEIGHT_MIN_US=1250,HEIGHT_MAX_US=1750;
constexpr float HEIGHT_SLEW_US_S=100;
inline bool validHeight(int left){return left>=HEIGHT_MIN_US&&left<=HEIGHT_MAX_US;}
inline int mirroredHeight(int left){return 3000-left;}
constexpr int SHARED_ENABLE=33;
// LEDC integer frequency readback can truncate a near-50 Hz timer to 49.
inline bool servoPwmValid(uint32_t duty,uint32_t expected,uint32_t frequency){
  return duty==expected&&frequency>=49&&frequency<=51;
}
struct Directions {
  uint32_t compat=COMPAT;
  uint8_t left=0,right=1; // User-confirmed: left normal, right inverted.
};
inline bool valid(const Directions &d){return d.compat==COMPAT&&d.left<=1&&d.right<=1;}
inline __attribute__((always_inline)) int wheelHz(int commonHz,int wheel,int testWheel,int testHz){
  return testWheel<0?commonHz:(wheel==testWheel?testHz:0);
}
inline bool testAllowed(int wheel,int speed,bool healthy,bool timerOK,bool busy,
                        uint32_t sampleAge,uint32_t hostAge){
  return wheel>=0&&wheel<=1&&speed!=0&&speed>=-200&&speed<=200&&healthy&&timerOK&&!busy&&
    sampleAge<=15000&&hostAge<=750000;
}
struct Controller {
  float rate=0,velocity=0,acceleration=0;
  float pTerm=0,dTerm=0,motionTerm=0,requestedAcceleration=0;
  bool saturated=false;
  void reset(){
    rate=velocity=acceleration=0;
    pTerm=dTerm=motionTerm=requestedAcceleration=0;saturated=false;
  }
  float update(float error,float measuredRate,float dt,const Settings &s,float motionAcceleration=0){
    if(!isfinite(error)||!isfinite(measuredRate)||!isfinite(motionAcceleration)||!isfinite(dt)||dt<=0||dt>.015f){reset();return 0;}
    rate+=dt/(s.derivativeTau+dt)*(measuredRate-rate);
    pTerm=s.kp*error;dTerm=s.kd*rate;
    motionTerm=motionAcceleration;requestedAcceleration=pTerm+dTerm+motionTerm;
    float lower=fmaxf(-s.accel,(-s.speed-velocity)/dt);
    float upper=fminf(s.accel,(s.speed-velocity)/dt);
    saturated=requestedAcceleration>upper||requestedAcceleration<lower;
    float next=clamp(velocity+clamp(requestedAcceleration,lower,upper)*dt,-s.speed,s.speed);
    acceleration=(next-velocity)/dt;
    velocity=next;
    return velocity;
  }
};
}
