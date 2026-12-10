#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <soc/gpio_struct.h>
#include <SparkFun_BMI270_Arduino_Library.h>
#include "../include/model.h"
#include "../include/motion.h"
#ifndef CALIBRATION_MODE
#define CALIBRATION_MODE 0
#endif
using namespace model;
DRAM_ATTR const int STEP[2]={25,27}, DIR[2]={26,32}, ENABLE[2]={SHARED_ENABLE,SHARED_ENABLE};
DRAM_ATTR bool INVERT[2]={false,true};
Directions directions;
bool servoOK=false;
int servoLeftUs=LEFT_CENTER_US,servoRightUs=RIGHT_CENTER_US;
int heightTargetLeftUs=LEFT_CENTER_US;
float heightLeftUs=LEFT_CENTER_US,heightSpeedUsS=HEIGHT_SLEW_US_S;
bool heightMoving=false;
uint32_t heightStamp=0;
void freezeHeight(){
  heightMoving=false;heightLeftUs=servoLeftUs;heightTargetLeftUs=servoLeftUs;
}
volatile bool testing=false;
volatile int testWheel=-1,testHz=0;
volatile uint32_t testStamp=0;

// LEDC is independent of Timer Group 0 used by the STEP ISR. Pinned Arduino 2.0.17.
uint32_t servoDutyRead[2]={},servoFreqRead[2]={};
bool startServoHold(){
  if(ledcSetup(0,50,16)==0 || ledcSetup(1,50,16)==0)return false;
  // Configure routing/channels before applying duty. Check peripheral readback;
  // this verifies software PWM state, not voltage at the servo connector.
  ledcAttachPin(RIGHT_SERVO_PIN,0);ledcAttachPin(LEFT_SERVO_PIN,1);
  const uint32_t rightDuty=(uint32_t(RIGHT_CENTER_US)*65536UL+10000)/20000;
  const uint32_t leftDuty=(uint32_t(LEFT_CENTER_US)*65536UL+10000)/20000;
  ledcWrite(0,rightDuty);ledcWrite(1,leftDuty);
  // Duty updates latch on PWM boundaries. Startup-only wait: do not validate
  // immediately after ledcWrite, before even one 20 ms servo frame has elapsed.
  delay(60);
  for(int i=0;i<2;i++){servoDutyRead[i]=ledcRead(i);servoFreqRead[i]=ledcReadFreq(i);}
  return servoPwmValid(servoDutyRead[0],rightDuty,servoFreqRead[0])&&
    servoPwmValid(servoDutyRead[1],leftDuty,servoFreqRead[1]);
}
constexpr int SDA_PIN=21,SCL_PIN=22;
constexpr uint32_t BAUD=115200, BUS_HZ=400000, PERIOD_US=5000, POLL_US=1000;
constexpr uint32_t STALE_US=15000, HEARTBEAT_US=750000, TICK_US=10, SETTLE_US=2000;
constexpr uint16_t BUS_TIMEOUT_MS=5, CAL_COUNT=400;
uint8_t ADDRESS=0x68;
const char *imuInitReason="IMU not initialized";
uint32_t notReady=0,readUs=0,controlUs=0,maxReadUs=0,maxControlUs=0,maxSampleGapUs=0;
float rawAccel[3]={},rawGyro[3]={};
constexpr float G=9.80665f;
BMI270 imu;
Preferences storage;
Calibration calibration, pending;
Settings settings;
// Keep this key stable across normal firmware uploads. Migrate older layouts
// explicitly instead of changing the key whenever a default/build changes.
constexpr char SETTINGS_KEY[]="pdonly1";
Settings savedSettings;
bool haveSavedSettings=false;
const char *settingsSource="defaults";
Controller controller;
Travel travel;
uint32_t travelStartSteps[2]={};
float travelPosition=0;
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
struct Pulse { bool high=false,forward=true,directionDirty=false; uint32_t edge=0,rise=0,dirAt=0; };
Pulse pulses[2];
volatile uint32_t stepCounts[2]={0,0},signedSteps[2]={0,0};

// Classic ESP32 only: ISR uses DRAM pin tables and direct GPIO registers so it
// does not depend on flash-resident Arduino GPIO wrappers during NVS operations.
void IRAM_ATTR fastWrite(int pin,bool high){
  if(pin<32){if(high)GPIO.out_w1ts=1UL<<pin;else GPIO.out_w1tc=1UL<<pin;}
  else {if(high)GPIO.out1_w1ts.val=1UL<<(pin-32);else GPIO.out1_w1tc.val=1UL<<(pin-32);}
}

void IRAM_ATTR pulseISR(){
  uint32_t now=micros();
  portENTER_CRITICAL_ISR(&mux);
  if((armed||testing) && (uint32_t(now-controlStamp)>STALE_US || uint32_t(now-heartbeatStamp)>HEARTBEAT_US || (testing&&uint32_t(now-testStamp)>1000000))){
    timerFault=(testing&&uint32_t(now-testStamp)>1000000)?3:(uint32_t(now-heartbeatStamp)>HEARTBEAT_US?2:1);
    armed=false; testing=false; commandedHz=0;
    fastWrite(ENABLE[0],HIGH);fastWrite(ENABLE[1],HIGH);
  }
  int32_t commonSpeed=commandedHz;
  for(int i=0;i<2;i++){
    Pulse &p=pulses[i];
    int32_t speed=wheelHz(commonSpeed,i,testing?testWheel:-1,testHz);
    if(p.high){
      if(uint32_t(now-p.edge)>=TICK_US){fastWrite(STEP[i],LOW);p.high=false;p.edge=micros();}
      continue;
    }
    if((!armed&&!testing)||speed==0||uint32_t(now-enableStamp)<SETTLE_US) continue;
    bool forward=speed>0;
    if(uint32_t(now-p.edge)<TICK_US)continue;
    if(p.directionDirty||forward!=p.forward){
      fastWrite(DIR[i],forward!=INVERT[i]);
      p.forward=forward;p.directionDirty=false;p.dirAt=micros();continue;
    }
    if(uint32_t(now-p.dirAt)<TICK_US)continue;
    uint32_t interval=1000000U/uint32_t(speed>0?speed:-speed);
    if(uint32_t(now-p.rise)<interval)continue;
    fastWrite(STEP[i],HIGH);stepCounts[i]++;signedSteps[i]+=forward?1U:uint32_t(-1);p.high=true;p.rise=p.edge=micros();
  }
  portEXIT_CRITICAL_ISR(&mux);
}
void disarm(const char *reason){
  portENTER_CRITICAL(&mux);
  armed=false;testing=false;commandedHz=0;testHz=0;testWheel=-1;
  digitalWrite(ENABLE[0],HIGH);digitalWrite(ENABLE[1],HIGH);
  portEXIT_CRITICAL(&mux);
  travel.cancel();freezeHeight();controller.reset();fault=reason;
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
bool settingsAreSaved(){
  return haveSavedSettings&&memcmp(&settings,&savedSettings,sizeof(Settings))==0;
}
bool persistSettings(){
  Settings readback;
  if(!save(SETTINGS_KEY,settings)||!load(SETTINGS_KEY,readback)||
     memcmp(&readback,&settings,sizeof(Settings))!=0){haveSavedSettings=false;return false;}
  savedSettings=readback;haveSavedSettings=true;settingsSource=SETTINGS_KEY;
  return true;
}
void loadSettings(){
  settings=Settings{};haveSavedSettings=false;settingsSource="defaults";
  if(load(SETTINGS_KEY,settings)){
    savedSettings=settings;haveSavedSettings=true;settingsSource=SETTINGS_KEY;return;
  }
  PreviousSettings previous;
  PreviousPIDSettings pid;
  if(load("pdstart2",previous)){settings=balanceSettings(previous);settingsSource="migrated:pdstart2";}
  else if(load("pdreturn1",previous)){settings=balanceSettings(previous);settingsSource="migrated:pdreturn1";}
  else if(load("rectpid1",pid)){settings=balanceSettings(pid);settingsSource="migrated:rectpid1";}
  else return;
  const char *source=settingsSource;
  persistSettings(); // Retain the imported values even if NVS is unavailable.
  settingsSource=source;
}
char tx[3072];size_t txSize=0,txSent=0;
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
  if(!Wire.begin(SDA_PIN,SCL_PIN)){imuInitReason="I2C bus initialization failed";return false;}
  Wire.setClock(BUS_HZ);Wire.setTimeOut(BUS_TIMEOUT_MS);
  uint8_t id=0;
  if(!readBytes(0,&id,1)||id!=0x24){
    ADDRESS=0x69;
    if(!readBytes(0,&id,1)||id!=0x24){imuInitReason="BMI270 chip ID missing at 0x68 and 0x69";return false;}
  }
  if(imu.beginI2C(ADDRESS,Wire)!=BMI2_OK){imuInitReason="BMI270 configuration image initialization failed";return false;}
  if(imu.disableAdvancedPowerSave()!=BMI2_OK){imuInitReason="BMI270 power-save configuration failed";return false;}
  bmi2_sens_config c[2]={};
  c[0].type=BMI2_ACCEL;c[0].cfg.acc.odr=BMI2_ACC_ODR_200HZ;
  c[0].cfg.acc.range=BMI2_ACC_RANGE_2G;c[0].cfg.acc.bwp=BMI2_ACC_NORMAL_AVG4;
  c[0].cfg.acc.filter_perf=BMI2_PERF_OPT_MODE;
  c[1].type=BMI2_GYRO;c[1].cfg.gyr.odr=BMI2_GYR_ODR_200HZ;
  c[1].cfg.gyr.range=BMI2_GYR_RANGE_250;c[1].cfg.gyr.bwp=BMI2_GYR_NORMAL_MODE;
  c[1].cfg.gyr.filter_perf=c[1].cfg.gyr.noise_perf=BMI2_PERF_OPT_MODE;
  c[1].cfg.gyr.ois_range=BMI2_GYR_OIS_250;
  if(imu.setConfigs(c,2)!=BMI2_OK){imuInitReason="BMI270 200Hz sensor configuration failed";return false;}
  delay(100);
  uint8_t cfg[4],status,error,power,powerConf;
  if(!readBytes(0x40,cfg,4)){imuInitReason="BMI270 config readback I2C failure";return false;}
  if(cfg[0]!=0xA9||cfg[1]!=0||cfg[2]!=0xE9||cfg[3]!=3){imuInitReason="BMI270 config readback mismatch (expected A9 00 E9 03)";return false;}
  if(!readBytes(0x21,&status,1)||!readBytes(2,&error,1)||!readBytes(0x7D,&power,1)||!readBytes(0x7C,&powerConf,1)){
    imuInitReason="BMI270 power/status readback I2C failure";return false;
  }
  if((status&15)!=1){imuInitReason="BMI270 internal initialization status invalid";return false;}
  if(error!=0){imuInitReason="BMI270 reports internal error register";return false;}
  if((power&6)!=6){imuInitReason="BMI270 accelerometer or gyro not powered";return false;}
  if(powerConf&1){imuInitReason="BMI270 advanced power save still enabled";return false;}
  imuInitReason="IMU initialized";return true;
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
  uint32_t readStart=micros();
  uint8_t status=0,b[12];
  if(!readBytes(3,&status,1)){errors++;healthy=false;healthCount=0;disarm("IMU read failure");if(collecting)cancelCalibration("calibration read failure");return;}
  if((status&0xC0)!=0xC0){notReady++;if(!lastSample)fault="waiting for paired accel/gyro data ready";return;}
  if(!readBytes(0x0C,b,12)){errors++;healthy=false;healthCount=0;disarm("IMU short read");if(collecting)cancelCalibration("calibration read failure");return;}
  float v[6];for(int i=0;i<3;i++){v[i]=word(b+6+2*i)/131.2f;v[i+3]=word(b+2*i)*G/16384;}
  uint32_t now=micros();float dt=lastSample?uint32_t(now-lastSample)*1e-6f:0.005f;
  readUs=uint32_t(now-readStart);if(readUs>maxReadUs)maxReadUs=readUs;
  if(lastSample&&uint32_t(now-lastSample)>maxSampleGapUs)maxSampleGapUs=uint32_t(now-lastSample);
  lastSample=now;dtLast=dt;
  for(int i=0;i<3;i++){rawGyro[i]=v[i];rawAccel[i]=v[i+3];}
  gravity=sqrtf(v[3]*v[3]+v[4]*v[4]+v[5]*v[5]);
  bool reasonable=gravity>5&&gravity<15&&fabsf(v[0])<240&&fabsf(v[1])<240&&fabsf(v[2])<240;
  if(!reasonable||dt>0.015f){healthy=false;healthCount=0;disarm(!reasonable?"IMU acceleration or gyro outside health bounds":"fresh IMU sample gap exceeds 15ms");}
  else if(++healthCount>=100){healthy=true;if(!armed&&!testing)fault=(calibrated||MANUAL_PITCH_TARGET_ENABLED)?"disarmed":"not calibrated";}
  float measured=accelPitch(v[3],v[4],v[5]);
  rollError=atan2f(v[3],v[5])-(calibrated?atan2f(calibration.ax,calibration.az):0);
  pitchVelocity=calibrated?pitchRate(calibration,v[0],v[1],v[2]):-v[0]*PI_F/180;
  if(healthCount<=1)pitch=measured;
  else {float alpha=settings.tau/(settings.tau+dt);pitch=alpha*(pitch+pitchVelocity*dt)+(1-alpha)*measured;}
  calibrationSample(v);
  if(testing){if(!healthy){disarm("test IMU fault");return;}portENTER_CRITICAL(&mux);controlStamp=now;portEXIT_CRITICAL(&mux);}
  uint32_t controlStart=micros();
  if(armed){
    float error=pitch-targetPitch(calibration);
    if(!healthy||fmaxf(fabsf(error),fabsf(rollError))*180/PI_F>settings.fall){disarm("fall or unhealthy IMU");return;}
    if(travel.active){
      uint32_t counts[2];
      portENTER_CRITICAL(&mux);counts[0]=signedSteps[0];counts[1]=signedSteps[1];portEXIT_CRITICAL(&mux);
      travelPosition=(float(int32_t(counts[0]-travelStartSteps[0]))+float(int32_t(counts[1]-travelStartSteps[1])))*.5f/hz(1);
      travel.update(dt,travelPosition,controller.velocity,error,pitchVelocity);
      if(travel.failed){disarm("travel failed to settle");return;}
    }
    float velocity=controller.update(error-travel.lean,pitchVelocity-travel.leanRate,dt,settings,travel.feedbackAcceleration);
    portENTER_CRITICAL(&mux);commandedHz=int32_t(hz(velocity));controlStamp=micros();portEXIT_CRITICAL(&mux);
  }
  controlUs=uint32_t(micros()-controlStart);if(controlUs>maxControlUs)maxControlUs=controlUs;
}
void updateHeight(){
  if(!heightMoving)return;
  uint32_t now=micros();
  if(!servoOK||!healthy||collecting||testing||uint32_t(now-lastSample)>STALE_US||
     uint32_t(now-heartbeatStamp)>HEARTBEAT_US){freezeHeight();return;}
  if(uint32_t(now-heightStamp)<20000)return;
  heightStamp=now; // No catch-up movement after a delayed loop.
  float delta=heightSpeedUsS*.02f;
  heightLeftUs+=clamp(float(heightTargetLeftUs)-heightLeftUs,-delta,delta);
  servoLeftUs=int(heightLeftUs+.5f);servoRightUs=mirroredHeight(servoLeftUs);
  const uint32_t leftDuty=(uint32_t(servoLeftUs)*65536UL+10000)/20000;
  const uint32_t rightDuty=(uint32_t(servoRightUs)*65536UL+10000)/20000;
  ledcWrite(1,leftDuty);ledcWrite(0,rightDuty);
  if(servoLeftUs==heightTargetLeftUs)heightMoving=false;
}
void exportCalibration(){
  if(!calibrated){event("not calibrated");return;}
  bool partial=txSent>0&&txSent<txSize;
  snprintf(tx,sizeof(tx),"%s{\"type\":\"calibration\",\"version\":%lu,\"compat\":%lu,\"axes\":\"right,forward,up\",\"units\":\"gyro:deg/s;gravity:m/s2\",\"bias\":[%.9g,%.9g,%.9g],\"gravity\":[%.9g,%.9g,%.9g]}\n",
    partial?"\n":"",(unsigned long)calibration.version,(unsigned long)calibration.compat,calibration.gx,calibration.gy,calibration.gz,calibration.ax,calibration.ay,calibration.az);
  txSize=strlen(tx);txSent=0;
}
void command(char *line){
  if(!strcmp(line,"ping")){portENTER_CRITICAL(&mux);heartbeatStamp=micros();portEXIT_CRITICAL(&mux);return;}
  if(!strcmp(line,"stop")||!strcmp(line,"disarm")){collecting=false;disarm("disarmed");event("disarmed");return;}
  if(!strcmp(line,"status")){event(calibrated?"calibrated":"not calibrated");return;}
  if(!strcmp(line,"export")){exportCalibration();return;}
  if(!strncmp(line,"move ",5)){
    float cm=0;int used=0;
    if(sscanf(line,"move %f %n",&cm,&used)!=1||!used||line[used]||!isfinite(cm)||fabsf(cm)<1||fabsf(cm)>50){
      event("move rejected: distance magnitude must be 1-50 cm");return;
    }
    if(CALIBRATION_MODE||!armed||testing||travel.active||!healthy||!servoOK||
       collecting||pendingValid||fabsf(controller.velocity)>.005f||fabsf(pitch-targetPitch(calibration))>3*PI_F/180||
       uint32_t(micros()-lastSample)>STALE_US||uint32_t(micros()-heartbeatStamp)>HEARTBEAT_US){
      event("move rejected: arm, settle near target, finish height/test/move first");return;
    }
    if(travel.start(cm/100,fminf(.03f,settings.speed*.8f),fminf(.03f,settings.accel*.25f))){
      portENTER_CRITICAL(&mux);travelStartSteps[0]=signedSteps[0];travelStartSteps[1]=signedSteps[1];portEXIT_CRITICAL(&mux);
      travelPosition=0;event("move started; distance is commanded-step estimate");
    }
    return;
  }
  if(!strncmp(line,"height_speed ",13)){
    int speed=0,used=0;
    if(sscanf(line,"height_speed %d %n",&speed,&used)!=1||!used||line[used]||speed<10||speed>500){
      event("servo speed rejected: integer 10-500 us/s required");return;
    }
    if(CALIBRATION_MODE||testing||collecting||pendingValid||!servoOK||!healthy||
       uint32_t(micros()-lastSample)>STALE_US||uint32_t(micros()-heartbeatStamp)>HEARTBEAT_US){
      event("servo speed rejected: need healthy live balance firmware");return;
    }
    heightSpeedUsS=speed;event("servo speed applied (RAM)");return;
  }
  int height=0,heightUsed=0;
  if(!strncmp(line,"height ",7)){
    if(sscanf(line,"height %d %n",&height,&heightUsed)!=1||!heightUsed||line[heightUsed]||!validHeight(height)){
      event("height rejected: integer 1250-1750 us required");return;
    }
    if(CALIBRATION_MODE||testing||collecting||pendingValid||!servoOK||!healthy||
       uint32_t(micros()-lastSample)>STALE_US||uint32_t(micros()-heartbeatStamp)>HEARTBEAT_US){
      event("height rejected: need healthy live balance firmware, no calibration/test");return;
    }
    heightTargetLeftUs=height;heightLeftUs=servoLeftUs;heightStamp=micros();
    heightMoving=servoLeftUs!=height;return;
  }
  if(armed||testing){event("rejected: stop before changing state/settings");return;}
  int a,b,used=0;
  if(sscanf(line,"directions %d %d %n",&a,&b,&used)==2&&used&&line[used]==0&&a>=0&&a<=1&&b>=0&&b<=1){
    Directions d;d.left=a;d.right=b;
    if(!save("directions2",d)){event("NVS write failed");return;}
    directions=d;
    portENTER_CRITICAL(&mux);
    INVERT[0]=a;INVERT[1]=b;
    for(int i=0;i<2;i++)pulses[i].directionDirty=true; // ISR applies only after STEP LOW and hold time
    portEXIT_CRITICAL(&mux);
    event("directions saved");return;
  }
  used=0;
  if(sscanf(line,"test %d %d %n",&a,&b,&used)==2&&used&&line[used]==0){
    if(CALIBRATION_MODE||!servoOK||!testAllowed(a,b,healthy,pulseTimer!=nullptr,collecting||pendingValid,
         uint32_t(micros()-lastSample),uint32_t(micros()-heartbeatStamp))){event("test rejected: check mode/health/heartbeat/limits");return;}
    controller.reset();fault="wheel test (supported, wheels lifted)";
    portENTER_CRITICAL(&mux);timerFault=0;testWheel=a;testHz=b;commandedHz=0;
    testStamp=controlStamp=enableStamp=micros();testing=true;digitalWrite(SHARED_ENABLE,LOW);portEXIT_CRITICAL(&mux);
    event("wheel test started: automatic stop after 1 second");return;
  }
  if(!strcmp(line,"arm")){
    if(!servoOK){event("arm rejected: servo PWM must be ready");return;}
    if(!armAllowed(CALIBRATION_MODE,calibrated||MANUAL_PITCH_TARGET_ENABLED,healthy,pulseTimer!=nullptr,collecting||pendingValid,
       uint32_t(micros()-lastSample),uint32_t(micros()-heartbeatStamp),
       fmaxf(fabsf(pitch-targetPitch(calibration)),fabsf(rollError))*180/PI_F,settings)||
       fabsf(gravity-G)>0.8f||fabsf(pitchVelocity)*180/PI_F>10){event("arm rejected: check health/window/mode/heartbeat");return;}
    controller.reset();fault="none";
    portENTER_CRITICAL(&mux);timerFault=0;controlStamp=enableStamp=micros();commandedHz=0;
    digitalWrite(ENABLE[0],LOW);digitalWrite(ENABLE[1],LOW);armed=true;portEXIT_CRITICAL(&mux);
    event("armed");return;
  }
  if(!strcmp(line,"calibrate")){
    if(!healthy){event("calibration rejected: need healthy stationary IMU");return;}
    freezeHeight();collecting=true;pendingValid=false;count=0;calStart=millis();
    for(int i=0;i<6;i++)sums[i]=squares[i]=0;
    event("hold intended upright pose STILL: 2s preparation then 400 samples; stationary is not necessarily balanced");return;
  }
  if(!strcmp(line,"cancel")){cancelCalibration("calibration cancelled");return;}
  if(!strcmp(line,"save_cal")){
    if(!pendingValid){event("no pending calibration");return;}
    if(!save("cal",pending)){event("NVS write failed");return;}
    calibration=pending;calibrated=true;pendingValid=false;healthCount=0;healthy=false;
    event("calibration saved; export a repo backup");return;
  }
  if(!strcmp(line,"clear_cal")){
    if(storageOK&&storage.isKey("cal")&&!storage.remove("cal")){event("NVS clear failed");return;}
    calibrated=false;pendingValid=collecting=false;disarm("not calibrated");event("not calibrated");return;
  }
  if(!strcmp(line,"save_settings")){event(persistSettings()?"settings saved":"settings save failed: NVS write/readback");return;}
  int n=0;Settings s;
  bool persist=!strncmp(line,"set_save ",9);
  const char *values=persist?line+9:!strncmp(line,"set ",4)?line+4:nullptr;
  if(values&&sscanf(values,"%f %f %f %f %f %f %f %f %n",&s.kp,&s.kd,&s.speed,&s.accel,&s.fall,&s.window,&s.tau,&s.derivativeTau,&n)==8&&n&&values[n]==0&&valid(s)){
    settings=s;controller.reset();
    event(persist?(persistSettings()?"settings saved":"settings save failed: NVS write/readback"):"settings applied (RAM)");return;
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
  snprintf(tx,sizeof(tx),"{\"type\":\"telemetry\",\"mode\":\"%s\",\"calibrated\":%s,\"armed\":%s,\"healthy\":%s,\"fault\":\"%s\",\"pitch_deg\":%.3f,\"target_deg\":%.3f,\"rate_dps\":%.3f,\"command_mps\":%.4f,\"command_rpm\":%.2f,\"shadow_accel\":%.3f,\"dt_ms\":%.3f,\"age_ms\":%lu,\"errors\":%lu,\"late\":%lu,\"cal_samples\":%u,\"pending\":%s,\"settings\":[%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g,%.6g]}\n",
    CALIBRATION_MODE?"calibration":"balance",calibrated?"true":"false",armed?"true":"false",healthy?"true":"false",fault,
    pitch*180/PI_F,(targetPitch(calibration)+travel.lean)*180/PI_F,pitchVelocity*180/PI_F,
    controller.velocity,rpm(controller.velocity),clamp(settings.kp*(pitch-targetPitch(calibration))+settings.kd*pitchVelocity,-settings.accel,settings.accel),
    dtLast*1000,(unsigned long)(uint32_t(micros()-lastSample)/1000),(unsigned long)errors,(unsigned long)late,count,pendingValid?"true":"false",
    settings.kp,settings.kd,settings.speed,settings.accel,settings.fall,settings.window,settings.tau,settings.derivativeTau);
  txSize=strlen(tx);txSent=0;
}
void diagnosticTelemetry(){
  if(txSent!=0||txSize<2)return;
  for(int i=0;i<2;i++){servoDutyRead[i]=ledcRead(i);servoFreqRead[i]=ledcReadFreq(i);}
  uint32_t leftCount,rightCount;int frequency,leftHz,rightHz;
  portENTER_CRITICAL(&mux);
  leftCount=stepCounts[0];rightCount=stepCounts[1];frequency=commandedHz;leftHz=wheelHz(frequency,0,testing?testWheel:-1,testHz);rightHz=wheelHz(frequency,1,testing?testWheel:-1,testHz);
  portEXIT_CRITICAL(&mux);
  size_t end=txSize-2;
  snprintf(tx+end,sizeof(tx)-end,",\"firmware\":\"phase2-5\",\"enable_left\":%d,\"enable_right\":%d,\"step_hz\":%d,\"steps_left\":%lu,\"steps_right\":%lu}\n",digitalRead(ENABLE[0]),digitalRead(ENABLE[1]),frequency,(unsigned long)leftCount,(unsigned long)rightCount);
  txSize=strlen(tx);
  end=txSize-2;
  snprintf(tx+end,sizeof(tx)-end,",\"left_step_hz\":%d,\"right_step_hz\":%d,\"testing\":%s,\"test_wheel\":%d,\"left_inverted\":%s,\"right_inverted\":%s,\"servo_pwm_ready\":%s,\"right_servo_us\":%d,\"left_servo_us\":%d}\n",
    leftHz,rightHz,testing?"true":"false",testing?testWheel:-1,INVERT[0]?"true":"false",INVERT[1]?"true":"false",
    servoOK?"true":"false",servoRightUs,servoLeftUs);
  txSize=strlen(tx);end=txSize-2;
  snprintf(tx+end,sizeof(tx)-end,",\"sensor_initialized\":%s,\"imu_address\":%u,\"health_count\":%lu,\"not_ready\":%lu,\"accel_xyz\":[%.4f,%.4f,%.4f],\"gyro_xyz\":[%.4f,%.4f,%.4f]}\n",
    sensorOK?"true":"false",ADDRESS,(unsigned long)healthCount,(unsigned long)notReady,
    rawAccel[0],rawAccel[1],rawAccel[2],rawGyro[0],rawGyro[1],rawGyro[2]);
  txSize=strlen(tx);end=txSize-2;
  snprintf(tx+end,sizeof(tx)-end,",\"build\":\"phase2-keys-pd-1\",\"servo_duty_read\":[%lu,%lu],\"servo_hz_read\":[%lu,%lu]}\n",
    (unsigned long)servoDutyRead[0],(unsigned long)servoDutyRead[1],(unsigned long)servoFreqRead[0],(unsigned long)servoFreqRead[1]);
  txSize=strlen(tx);end=txSize-2;
  snprintf(tx+end,sizeof(tx)-end,",\"read_us\":%lu,\"control_us\":%lu,\"max_read_us\":%lu,\"max_control_us\":%lu,\"max_sample_gap_us\":%lu,\"saturated\":%s,\"command_accel\":%.4f,\"com_axle_m\":%.6f}\n",
    (unsigned long)readUs,(unsigned long)controlUs,(unsigned long)maxReadUs,(unsigned long)maxControlUs,(unsigned long)maxSampleGapUs,controller.saturated?"true":"false",controller.acceleration,COM_AXLE_M);
  txSize=strlen(tx);end=txSize-2;
  snprintf(tx+end,sizeof(tx)-end,",\"error_deg\":%.4f,\"p_accel\":%.5f,\"d_accel\":%.5f,\"requested_accel\":%.5f,\"angle_i_enabled\":false,\"position_hold_enabled\":false}\n",
    (pitch-targetPitch(calibration)-travel.lean)*180/PI_F,controller.pTerm,controller.dTerm,controller.requestedAcceleration);

  txSize=strlen(tx);end=txSize-2;
  snprintf(tx+end,sizeof(tx)-end,",\"settings_saved\":%s,\"settings_source\":\"%s\",\"settings_storage_ok\":%s,\"atomic_settings_save\":true}\n",
    settingsAreSaved()?"true":"false",settingsSource,storageOK?"true":"false");
  txSize=strlen(tx);end=txSize-2;
  snprintf(tx+end,sizeof(tx)-end,",\"manual_target\":%s,\"gyro_bias_calibrated\":%s,\"target_source\":\"%s\"}\n",
    MANUAL_PITCH_TARGET_ENABLED?"true":"false",calibrated?"true":"false",MANUAL_PITCH_TARGET_ENABLED?"manual":"calibration");
  txSize=strlen(tx);end=txSize-2;
  snprintf(tx+end,sizeof(tx)-end,",\"height_control\":true,\"height_available\":%s,\"height_target_left_us\":%d,\"height_target_right_us\":%d,\"height_moving\":%s}\n",
    !CALIBRATION_MODE&&!testing&&!collecting&&!pendingValid&&servoOK&&healthy?"true":"false",heightTargetLeftUs,mirroredHeight(heightTargetLeftUs),heightMoving?"true":"false");
  txSize=strlen(tx);end=txSize-2;
  snprintf(tx+end,sizeof(tx)-end,",\"move_control\":true,\"move_active\":%s,\"move_state\":\"%s\",\"move_goal_m\":%.3f,\"move_est_m\":%.4f,\"move_lean_deg\":%.3f,\"motion_accel\":%.4f}\n",
    travel.active?"true":"false",travel.state,travel.goal,travelPosition,travel.lean*180/PI_F,controller.motionTerm);
  txSize=strlen(tx);end=txSize-2;
  snprintf(tx+end,sizeof(tx)-end,",\"arrow_control\":true,\"height_speed_us_s\":%.0f}\n",heightSpeedUsS);
  txSize=strlen(tx);
}
void setup(){
  for(int i=0;i<2;i++){digitalWrite(ENABLE[i],HIGH);pinMode(ENABLE[i],OUTPUT);digitalWrite(STEP[i],LOW);pinMode(STEP[i],OUTPUT);digitalWrite(DIR[i],!INVERT[i]);pinMode(DIR[i],OUTPUT);}
  Serial.begin(BAUD);delay(20);
  storageOK=storage.begin("phase2balance",false);
  calibrated=load("cal",calibration);
  loadSettings();
  load("directions2",directions);INVERT[0]=directions.left;INVERT[1]=directions.right;
  for(int i=0;i<2;i++)digitalWrite(DIR[i],!INVERT[i]);
  servoOK=startServoHold();
  sensorOK=initIMU();fault=!servoOK?"servo PWM initialization or readback failed":!sensorOK?imuInitReason:(calibrated||MANUAL_PITCH_TARGET_ENABLED)?"disarmed":"not calibrated";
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
  if(timerFault){uint8_t f=timerFault;timerFault=0;disarm(f==3?"wheel test complete":f==2?"host heartbeat lost":"control watchdog");}
  if(sensorOK&&uint32_t(now-lastSchedule)>=POLL_US){
    if(uint32_t(now-lastSchedule)>PERIOD_US+2500){late++;if(armed||testing)disarm("control deadline missed");}
    lastSchedule=now;sample();
  }
  if(lastSample&&uint32_t(micros()-lastSample)>STALE_US){healthy=false;healthCount=0;if(armed||testing)disarm("stale IMU");else fault="no fresh IMU sample within 15ms";}
  if(collecting&&uint32_t(millis()-calStart)>10000)cancelCalibration("calibration timeout");
  receive();updateHeight();pumpTx();
  // Keep the full diagnostic frame below the 115200-baud budget.
  if(uint32_t(millis()-lastPrint)>=200){lastPrint=millis();if(txSent==txSize){telemetry();diagnosticTelemetry();}}
}



