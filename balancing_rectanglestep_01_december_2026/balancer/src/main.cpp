#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <soc/gpio_struct.h>
#include <SparkFun_BMI270_Arduino_Library.h>
#include "../include/model.h"
#ifndef CALIBRATION_MODE
#define CALIBRATION_MODE 0
#endif
using namespace model;
DRAM_ATTR const int STEP[2]={25,27}, DIR[2]={26,32}, ENABLE[2]={19,33};
DRAM_ATTR const bool INVERT[2]={true,false};
constexpr int SDA_PIN=21,SCL_PIN=22;
constexpr uint32_t BAUD=115200, BUS_HZ=100000, PERIOD_US=5000;
constexpr uint32_t STALE_US=15000, HEARTBEAT_US=750000, TICK_US=10, SETTLE_US=2000;
constexpr uint16_t BUS_TIMEOUT_MS=5, CAL_COUNT=400;
constexpr uint8_t ADDRESS=0x68;
constexpr float G=9.80665f;
BMI270 imu;
Preferences storage;
Calibration calibration, pending;
Settings settings;
Controller controller;
bool calibrated=false, pendingValid=false, healthy=false, collecting=false;
bool sensorOK=false, storageOK=false;
uint32_t lastSample=0,lastSchedule=0,lastPrint=0,late=0,errors=0,healthCount=0;
float pitch=0,pitchVelocity=0,gravity=0,dtLast=0,rollError=0;
double sums[6]={}, squares[6]={};
uint16_t count=0;
uint32_t calStart=0;
const char *fault="boot";
hw_timer_t *pulseTimer=nullptr;
portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;
volatile bool armed=false;
volatile uint8_t timerFault=0;
volatile int32_t commandedHz=0;
volatile uint32_t controlStamp=0,heartbeatStamp=0,enableStamp=0;
struct Pulse { bool high=false,forward=true; uint32_t edge=0,rise=0,dirAt=0; };
Pulse pulses[2];
volatile uint32_t stepCounts[2]={0,0};

// Classic ESP32 only: ISR uses DRAM pin tables and direct GPIO registers so it
// does not depend on flash-resident Arduino GPIO wrappers during NVS operations.
void IRAM_ATTR fastWrite(int pin,bool high){
  if(pin<32){if(high)GPIO.out_w1ts=1UL<<pin;else GPIO.out_w1tc=1UL<<pin;}
  else {if(high)GPIO.out1_w1ts.val=1UL<<(pin-32);else GPIO.out1_w1tc.val=1UL<<(pin-32);}
}

void IRAM_ATTR pulseISR(){
  uint32_t now=micros();
  portENTER_CRITICAL_ISR(&mux);
  if(armed && (uint32_t(now-controlStamp)>STALE_US || uint32_t(now-heartbeatStamp)>HEARTBEAT_US)){
    timerFault=uint32_t(now-heartbeatStamp)>HEARTBEAT_US?2:1;
    armed=false; commandedHz=0;
    fastWrite(ENABLE[0],HIGH);fastWrite(ENABLE[1],HIGH);
  }
  int32_t speed=commandedHz;
  for(int i=0;i<2;i++){
    Pulse &p=pulses[i];
    if(p.high){
      if(uint32_t(now-p.edge)>=TICK_US){fastWrite(STEP[i],LOW);p.high=false;p.edge=micros();}
      continue;
    }
    if(!armed||speed==0||uint32_t(now-enableStamp)<SETTLE_US) continue;
    bool forward=speed>0;
    if(uint32_t(now-p.edge)<TICK_US)continue;
    if(forward!=p.forward){
      fastWrite(DIR[i],forward!=INVERT[i]);
      p.forward=forward;p.dirAt=micros();continue;
    }
    if(uint32_t(now-p.dirAt)<TICK_US)continue;
    uint32_t interval=1000000U/uint32_t(speed>0?speed:-speed);
    if(uint32_t(now-p.rise)<interval)continue;
    fastWrite(STEP[i],HIGH);stepCounts[i]++;p.high=true;p.rise=p.edge=micros();
  }
  portEXIT_CRITICAL_ISR(&mux);
}
void disarm(const char *reason){
  portENTER_CRITICAL(&mux);
  armed=false;commandedHz=0;
  digitalWrite(ENABLE[0],HIGH);digitalWrite(ENABLE[1],HIGH);
  portEXIT_CRITICAL(&mux);
  controller.reset();fault=reason;
  // Every stop/fault requires a fresh healthy-data qualification before a new
  // explicit arm. An already buffered arm cannot immediately undo a watchdog.
  healthy=false;healthCount=0;
}
uint32_t checksum(const void *data,size_t n){
  uint32_t h=2166136261UL;auto p=(const uint8_t*)data;
  while(n--)h=(h^*p++)*16777619UL;return h;
}
template<class T> struct Stored {T value;uint32_t hash;};
template<class T> bool load(const char *key,T &value){
  Stored<T> record{};
  if(!storageOK||storage.getBytesLength(key)!=sizeof(record))return false;
  if(storage.getBytes(key,&record,sizeof(record))!=sizeof(record))return false;
  if(record.hash!=checksum(&record.value,sizeof(T))||!valid(record.value))return false;
  value=record.value;return true;
}
template<class T> bool save(const char *key,const T &value){
  if(!storageOK)return false;
  Stored<T> record{value,checksum(&value,sizeof(T))};
  return storage.putBytes(key,&record,sizeof(record))==sizeof(record);
}
char tx[1600];size_t txSize=0,txSent=0;
void event(const char *message){
  // Complete a partially emitted line with LF before replacing it. Host ignores
  // incomplete JSON; protocol replies have priority over periodic telemetry.
  bool partial=txSent>0&&txSent<txSize;
  snprintf(tx,sizeof(tx),"%s{\"type\":\"event\",\"message\":\"%s\"}\n",partial?"\n":"",message);
  txSize=strlen(tx);txSent=0;
}
void pumpTx(){
  size_t n=txSize-txSent;int room=Serial.availableForWrite();
  if(room<=0)return;n=min(n,size_t(room));n=min(n,size_t(64));
  if(n)txSent+=Serial.write((uint8_t*)tx+txSent,n);
}
bool readBytes(uint8_t reg,uint8_t *data,size_t n){
  Wire.beginTransmission(ADDRESS);Wire.write(reg);
  if(Wire.endTransmission(false))return false;
  if(Wire.requestFrom(ADDRESS,n,true)!=n){while(Wire.available())Wire.read();return false;}
  for(size_t i=0;i<n;i++)data[i]=Wire.read();return true;
}
int16_t word(const uint8_t *p){return int16_t(uint16_t(p[0])|(uint16_t(p[1])<<8));}
bool initIMU(){
  if(!Wire.begin(SDA_PIN,SCL_PIN))return false;
  Wire.setClock(BUS_HZ);Wire.setTimeOut(BUS_TIMEOUT_MS);
  uint8_t id=0;if(!readBytes(0,&id,1)||id!=0x24)return false;
  if(imu.beginI2C(ADDRESS,Wire)!=BMI2_OK||imu.disableAdvancedPowerSave()!=BMI2_OK)return false;
  bmi2_sens_config c[2]={};
  c[0].type=BMI2_ACCEL;c[0].cfg.acc.odr=BMI2_ACC_ODR_200HZ;
  c[0].cfg.acc.range=BMI2_ACC_RANGE_2G;c[0].cfg.acc.bwp=BMI2_ACC_NORMAL_AVG4;
  c[0].cfg.acc.filter_perf=BMI2_PERF_OPT_MODE;
  c[1].type=BMI2_GYRO;c[1].cfg.gyr.odr=BMI2_GYR_ODR_200HZ;
  c[1].cfg.gyr.range=BMI2_GYR_RANGE_250;c[1].cfg.gyr.bwp=BMI2_GYR_NORMAL_MODE;
  c[1].cfg.gyr.filter_perf=c[1].cfg.gyr.noise_perf=BMI2_PERF_OPT_MODE;
  c[1].cfg.gyr.ois_range=BMI2_GYR_OIS_250;
  if(imu.setConfigs(c,2)!=BMI2_OK)return false;
  delay(100);
  uint8_t cfg[4],status,error,power,powerConf;
  return readBytes(0x40,cfg,4)&&cfg[0]==0xA9&&cfg[1]==0&&cfg[2]==0xE9&&cfg[3]==3&&
    readBytes(0x21,&status,1)&&(status&15)==1&&readBytes(2,&error,1)&&error==0&&
    readBytes(0x7D,&power,1)&&(power&6)==6&&readBytes(0x7C,&powerConf,1)&&!(powerConf&1);
}
void cancelCalibration(const char *why){collecting=false;pendingValid=false;event(why);}
void calibrationSample(const float *v){
  if(!collecting||uint32_t(millis()-calStart)<2000)return;
  if(fabsf(gravity-G)>0.8f){cancelCalibration("calibration rejected: acceleration");return;}
  for(int i=0;i<6;i++){
    if(i<3&&fabsf(v[i])>8){cancelCalibration("calibration rejected: rotation");return;}
    sums[i]+=v[i];squares[i]+=double(v[i])*v[i];
  }
  if(++count<CAL_COUNT)return;
  for(int i=0;i<6;i++){
    double variance=fmax(0.0,squares[i]/count-pow(sums[i]/count,2));
    if(variance>(i<3?0.25:0.04)){cancelCalibration("calibration rejected: motion variance");return;}
  }
  pending=Calibration{};
  pending.gx=sums[0]/count;pending.gy=sums[1]/count;pending.gz=sums[2]/count;
  pending.ax=sums[3]/count;pending.ay=sums[4]/count;pending.az=sums[5]/count;
  collecting=false;pendingValid=valid(pending);
  event(pendingValid?"calibration ready: save_cal to persist":"calibration rejected: pose");
}
void sample(){
  uint8_t status=0,b[12];
  if(!readBytes(3,&status,1)){errors++;healthy=false;healthCount=0;disarm("IMU read failure");if(collecting)cancelCalibration("calibration read failure");return;}
  if((status&0xC0)!=0xC0)return;
  if(!readBytes(0x0C,b,12)){errors++;healthy=false;healthCount=0;disarm("IMU short read");if(collecting)cancelCalibration("calibration read failure");return;}
  float v[6];for(int i=0;i<3;i++){v[i]=word(b+6+2*i)/131.2f;v[i+3]=word(b+2*i)*G/16384;}
  uint32_t now=micros();float dt=lastSample?uint32_t(now-lastSample)*1e-6f:0.005f;
  lastSample=now;dtLast=dt;
  gravity=sqrtf(v[3]*v[3]+v[4]*v[4]+v[5]*v[5]);
  bool reasonable=gravity>5&&gravity<15&&fabsf(v[0])<240&&fabsf(v[1])<240&&fabsf(v[2])<240;
  if(!reasonable||dt>0.015f){healthy=false;healthCount=0;disarm("IMU range or timing fault");}
  else if(++healthCount>=100)healthy=true;
  float measured=accelPitch(v[3],v[4],v[5]);
  rollError=calibrated?atan2f(v[4],v[5])-atan2f(calibration.ay,calibration.az):0;
  pitchVelocity=calibrated?pitchRate(calibration,v[0],v[1],v[2]):v[1]*PI_F/180;
  if(healthCount<=1)pitch=measured;
  else {float alpha=settings.tau/(settings.tau+dt);pitch=alpha*(pitch+pitchVelocity*dt)+(1-alpha)*measured;}
  calibrationSample(v);
  if(armed){
    float error=pitch-reference(calibration);
    if(!healthy||fmaxf(fabsf(error),fabsf(rollError))*180/PI_F>settings.fall){disarm("fall or unhealthy IMU");return;}
    float velocity=controller.update(error,pitchVelocity,dt,settings);
    portENTER_CRITICAL(&mux);commandedHz=int32_t(hz(velocity));controlStamp=now;portEXIT_CRITICAL(&mux);
  }
}
void exportCalibration(){
  if(!calibrated){event("not calibrated");return;}
  bool partial=txSent>0&&txSent<txSize;
  snprintf(tx,sizeof(tx),"%s{\"type\":\"calibration\",\"version\":%lu,\"compat\":%lu,\"axes\":\"forward,left,up\",\"units\":\"gyro:deg/s;gravity:m/s2\",\"bias\":[%.9g,%.9g,%.9g],\"gravity\":[%.9g,%.9g,%.9g]}\n",
    partial?"\n":"",(unsigned long)calibration.version,(unsigned long)calibration.compat,calibration.gx,calibration.gy,calibration.gz,calibration.ax,calibration.ay,calibration.az);
  txSize=strlen(tx);txSent=0;
}
void command(char *line){
  if(!strcmp(line,"ping")){portENTER_CRITICAL(&mux);heartbeatStamp=micros();portEXIT_CRITICAL(&mux);return;}
  if(!strcmp(line,"stop")||!strcmp(line,"disarm")){collecting=false;disarm("disarmed");event("disarmed");return;}
  if(!strcmp(line,"status")){event(calibrated?"calibrated":"not calibrated");return;}
  if(!strcmp(line,"export")){exportCalibration();return;}
  if(armed){event("rejected: disarm before changing state/settings");return;}
  if(!strcmp(line,"arm")){
    if(!armAllowed(CALIBRATION_MODE,calibrated,healthy,pulseTimer!=nullptr,collecting||pendingValid,
       uint32_t(micros()-lastSample),uint32_t(micros()-heartbeatStamp),
       fmaxf(fabsf(pitch-reference(calibration)),fabsf(rollError))*180/PI_F,settings)||
       fabsf(gravity-G)>0.8f||fabsf(pitchVelocity)*180/PI_F>10){event(!calibrated?"not calibrated":"arm rejected: check health/window/mode/heartbeat");return;}
    controller.reset();fault="none";
    portENTER_CRITICAL(&mux);timerFault=0;controlStamp=enableStamp=micros();commandedHz=0;
    digitalWrite(ENABLE[0],LOW);digitalWrite(ENABLE[1],LOW);armed=true;portEXIT_CRITICAL(&mux);
    event("armed");return;
  }
  if(!strcmp(line,"calibrate")){
    if(!CALIBRATION_MODE||!healthy){event("use healthy calibration firmware");return;}
    collecting=true;pendingValid=false;count=0;calStart=millis();
    for(int i=0;i<6;i++)sums[i]=squares[i]=0;
    event("hold intended upright pose STILL: 2s preparation then 400 samples; stationary is not necessarily balanced");return;
  }
  if(!strcmp(line,"cancel")){cancelCalibration("calibration cancelled");return;}
  if(!strcmp(line,"save_cal")){
    if(!CALIBRATION_MODE||!pendingValid){event("no pending calibration");return;}
    if(!save("cal",pending)){event("NVS write failed");return;}
    calibration=pending;calibrated=true;pendingValid=false;healthCount=0;healthy=false;
    event("calibration saved; export a repo backup");return;
  }
  if(!strcmp(line,"clear_cal")){
    if(storageOK&&storage.isKey("cal")&&!storage.remove("cal")){event("NVS clear failed");return;}
    calibrated=false;pendingValid=collecting=false;disarm("not calibrated");event("not calibrated");return;
  }
  if(!strcmp(line,"save_settings")){event(save("settings",settings)?"settings saved":"NVS write failed");return;}
  int n=0;Settings s;
  if(sscanf(line,"set %f %f %f %f %f %f %f %f %f %n",&s.kp,&s.ki,&s.kd,&s.speed,&s.accel,&s.fall,&s.window,&s.tau,&s.derivativeTau,&n)==9&&n&&line[n]==0&&valid(s)){
    settings=s;controller.reset();event("settings applied (RAM)");return;
  }
  Calibration c;unsigned long version,compat;n=0;
  if(sscanf(line,"restore %lu %lu %f %f %f %f %f %f %n",&version,&compat,&c.gx,&c.gy,&c.gz,&c.ax,&c.ay,&c.az,&n)==8&&n&&line[n]==0){
    c.version=version;c.compat=compat;
    if(!valid(c)){event("incompatible/invalid calibration");return;}
    if(!save("cal",c)){event("NVS write failed");return;}
    calibration=c;calibrated=true;healthCount=0;healthy=false;pendingValid=collecting=false;event("calibration restored");return;
  }
  event("rejected command or out-of-range values");
}
void receive(){
  static char line[256];static size_t len=0;static bool bad=false;
  static int badByte=-1;static bool overflow=false;
  for(int budget=0;budget<32&&Serial.available();budget++){
    int received=Serial.read();
    if(received<0)break; // A transient empty read is not a received 0xFF byte.
    char c=(char)received;
    if(c=='\n'||c=='\r'){
      if(bad){
        disarm("invalid serial frame");
        char detail[160];
        snprintf(detail,sizeof(detail),"invalid serial frame: first_bad_byte=0x%02X length=%u overflow=%s; drivers disabled",
                 badByte<0?0:badByte,(unsigned)len,overflow?"yes":"no");
        event(detail);
      }
      else if(len){line[len]=0;command(line);}
      len=0;bad=false;badByte=-1;overflow=false;
    }else if(c>=32&&c<=126&&len<sizeof(line)-1&&!bad)line[len++]=c;
    else {
      if(!bad){badByte=received;overflow=(len>=sizeof(line)-1);}
      bad=true;
    }
  }
}
void telemetry(){
  if(txSent!=txSize)return;
  snprintf(tx,sizeof(tx),"{\"type\":\"telemetry\",\"mode\":\"%s\",\"calibrated\":%s,\"armed\":%s,\"healthy\":%s,\"fault\":\"%s\",\"pitch_deg\":%.3f,\"target_deg\":%.3f,\"rate_dps\":%.3f,\"command_mps\":%.4f,\"command_rpm\":%.2f,\"shadow_accel\":%.3f,\"dt_ms\":%.3f,\"age_ms\":%lu,\"errors\":%lu,\"late\":%lu,\"cal_samples\":%u,\"pending\":%s,\"settings\":[%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g]}\n",
    CALIBRATION_MODE?"calibration":"balance",calibrated?"true":"false",armed?"true":"false",healthy?"true":"false",fault,
    pitch*180/PI_F,calibrated?reference(calibration)*180/PI_F:0,pitchVelocity*180/PI_F,
    controller.velocity,rpm(controller.velocity),calibrated?clamp(settings.kp*(pitch-reference(calibration))+settings.kd*pitchVelocity,-settings.accel,settings.accel):0,
    dtLast*1000,(unsigned long)(uint32_t(micros()-lastSample)/1000),(unsigned long)errors,(unsigned long)late,count,pendingValid?"true":"false",
    settings.kp,settings.ki,settings.kd,settings.speed,settings.accel,settings.fall,settings.window,settings.tau,settings.derivativeTau);
  txSize=strlen(tx);txSent=0;
}
void diagnosticTelemetry(){
  if(txSent!=0||txSize<2)return;
  uint32_t leftCount,rightCount;int frequency;
  portENTER_CRITICAL(&mux);
  leftCount=stepCounts[0];rightCount=stepCounts[1];frequency=commandedHz;
  portEXIT_CRITICAL(&mux);
  size_t end=txSize-2;
  snprintf(tx+end,sizeof(tx)-end,",\"firmware\":\"balance-diag-1\",\"enable_left\":%d,\"enable_right\":%d,\"step_hz\":%d,\"steps_left\":%lu,\"steps_right\":%lu}\n",digitalRead(ENABLE[0]),digitalRead(ENABLE[1]),frequency,(unsigned long)leftCount,(unsigned long)rightCount);
  txSize=strlen(tx);
}
void setup(){
  for(int i=0;i<2;i++){digitalWrite(ENABLE[i],HIGH);pinMode(ENABLE[i],OUTPUT);digitalWrite(STEP[i],LOW);pinMode(STEP[i],OUTPUT);digitalWrite(DIR[i],!INVERT[i]);pinMode(DIR[i],OUTPUT);}
  Serial.begin(BAUD);delay(20);
  storageOK=storage.begin("rectbalance",false);
  calibrated=load("cal",calibration);load("settings",settings);
  sensorOK=initIMU();fault=!sensorOK?"BMI270 init failed":calibrated?"disarmed":"not calibrated";
  if(!CALIBRATION_MODE){
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    pulseTimer=timerBegin(1000000);if(pulseTimer){timerAttachInterrupt(pulseTimer,pulseISR);timerAlarm(pulseTimer,TICK_US,true,0);}
#else
    pulseTimer=timerBegin(0,80,true);if(pulseTimer){timerAttachInterrupt(pulseTimer,pulseISR,true);timerAlarmWrite(pulseTimer,TICK_US,true);timerAlarmEnable(pulseTimer);}
#endif
  }
  lastSchedule=micros();event(fault);
}
void loop(){
  uint32_t now=micros();
  if(timerFault){uint8_t f=timerFault;timerFault=0;disarm(f==2?"host heartbeat lost":"control watchdog");}
  if(sensorOK&&uint32_t(now-lastSchedule)>=PERIOD_US){
    if(uint32_t(now-lastSchedule)>PERIOD_US+2500){late++;if(armed)disarm("control deadline missed");}
    lastSchedule=now;sample();
  }
  if(lastSample&&uint32_t(micros()-lastSample)>STALE_US){healthy=false;healthCount=0;if(armed)disarm("stale IMU");}
  if(collecting&&uint32_t(millis()-calStart)>10000)cancelCalibration("calibration timeout");
  receive();pumpTx();
  if(uint32_t(millis()-lastPrint)>=100){lastPrint=millis();if(txSent==txSize){telemetry();diagnosticTelemetry();}}
}



