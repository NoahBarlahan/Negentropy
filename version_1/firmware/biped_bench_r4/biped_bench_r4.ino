// Supported bench experiments, not autonomous balance. No automatic movement.
#include <Servo.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "imu_sensor.h"

constexpr byte PINS[4] = {2,3,4,5}; // L thigh, L knee, R thigh, R knee
constexpr uint32_t WATCHDOG_MS=750, UPDATE_MS=20;
constexpr int SLEW_US_PER_TICK=2; // 100 us/s command limit, not measured shaft speed
constexpr float TILT_TRIP_DEG=50;
struct Joint { int center=1500, direction=1, amplitude=0, low=1400, high=1600;
  bool configured=false, measured=false; int target=1500, output=1500; };
Joint cfg[4]; Servo motors[4];
enum Mode { OFF, ARMED, JOGGING, STEPPING, FAULT };
Mode mode=OFF;
bool externalPower=false, mounting=false;
uint32_t heartbeat=0,lastUpdate=0,lastState=0,started=0;
unsigned cycleMs=4000;
float phase=0;
char line[120]; size_t used=0; bool overflow=false;
const char* modeName(){
  switch(mode){case OFF:return "OFF";case ARMED:return "ARMED";
    case JOGGING:return "JOG";case STEPPING:return "STEP";default:return "FAULT";}
}
void release(const char* reason, bool fault=false){
  for(byte j=0;j<4;j++){motors[j].detach();pinMode(PINS[j],INPUT);}
  mode=fault?FAULT:OFF;externalPower=false;mounting=false;
  Serial.print(fault?"FAULT ":"OK STOP ");Serial.println(reason);
}
bool permitted(){return mode==ARMED||mode==JOGGING||mode==STEPPING;}
bool freshImu(){return imuReady && uint32_t(micros()-lastGood)<100000;}
bool attachJoint(byte j){
  // First attachment can jump to center; no measured shaft position exists.
  motors[j].writeMicroseconds(cfg[j].center);
  motors[j].attach(PINS[j],1000,2000);
  if(!motors[j].attached()){release("ATTACH_FAILED",true);return false;}
  cfg[j].output=cfg[j].target=cfg[j].center;
  motors[j].writeMicroseconds(cfg[j].output);return true;
}
void execute(){
  line[used]='\0'; int j,c,d,a,lo,hi,measured,p;unsigned period;char extra;
  if(!strcmp(line,"STOP")){release("USER");return;}
  if(!strcmp(line,"PING")){heartbeat=millis();return;}
  if(!strcmp(line,"HELLO")){Serial.println("BIPED1 pins=2,3,4,5 axes=+X_right,+Y_forward,+Z_up");return;}
  if(!strcmp(line,"POWER EXTERNAL")){
    if(mode!=OFF){Serial.println("ERR STOP first");return;}
    externalPower=true;Serial.println("OK power acknowledgment only; voltage NOT measured");return;
  }
  if(!strcmp(line,"MOUNT CONFIRMED")){
    if(mode!=OFF){Serial.println("ERR STOP first");return;}
    mounting=true;Serial.println("OK mounting acknowledged");return;
  }
  if(sscanf(line,"CONFIG %d %d %d %d %d %d %d %c",&j,&c,&d,&a,&lo,&hi,&measured,&extra)==7){
    if(mode!=OFF || j<0||j>3||lo<1000||hi>2000||lo>=hi||c<lo||c>hi ||
       (d!=1&&d!=-1)||a<0||a>150||c-a<lo||c+a>hi||(measured!=0&&measured!=1)){
      Serial.println("ERR CONFIG bounds/state");return;
    }
    cfg[j].center=c;cfg[j].direction=d;cfg[j].amplitude=a;cfg[j].low=lo;cfg[j].high=hi;
    cfg[j].measured=measured;cfg[j].configured=true;
    Serial.print("OK ");Serial.println(line);return;
  }
  if(!strcmp(line,"ARM")){
    if(mode!=OFF||!externalPower||!mounting||!freshImu()){
      Serial.println("ERR ARM needs OFF, external power acknowledgment, mounting, fresh IMU");return;
    }
    mode=ARMED;heartbeat=millis();Serial.println("OK ARMED outputs still detached");return;
  }
  if(sscanf(line,"JOG %d %d %c",&j,&p,&extra)==2){
    if(!permitted()||mode==STEPPING||j<0||j>3||!cfg[j].configured||p<cfg[j].low||p>cfg[j].high){
      Serial.println("ERR JOG state/index/limits/config");return;
    }
    // JOG always releases all other joints; robot must be externally supported.
    for(byte k=0;k<4;k++)if(k!=j){motors[k].detach();pinMode(PINS[k],INPUT);}
    if(!motors[j].attached()&&!attachJoint(j))return;
    cfg[j].target=p;mode=JOGGING;Serial.print("OK ");Serial.println(line);return;
  }
  if(sscanf(line,"STEP %u %c",&period,&extra)==1){
    if(mode!=ARMED||period<2000||period>10000){Serial.println("ERR STEP needs ARMED and period 2000..10000ms");return;}
    for(byte k=0;k<4;k++)if(!cfg[k].configured||!cfg[k].measured||cfg[k].amplitude==0){
      Serial.println("ERR STEP needs all joints measured, configured, nonzero amplitude");return;
    }
    for(byte k=0;k<4;k++)if(!attachJoint(k))return;
    cycleMs=period;started=millis();mode=STEPPING;
    Serial.println("OK STEP open-loop supported experiment; NO balance correction");return;
  }
  Serial.println("ERR unknown/malformed command");
}
void serviceCommands(){
  // Bound processing so an input flood cannot monopolize control.
  for(byte n=0;n<128&&Serial.available();n++){
    char ch=Serial.read();
    if(ch=='\n'){if(!overflow)execute();used=0;overflow=false;}
    else if(ch!='\r'&&!overflow){
      if(used<sizeof(line)-1)line[used++]=ch;
      else{used=0;overflow=true;release("COMMAND_OVERFLOW",true);}
    }
  }
}
void serviceMotors(){
  uint32_t now=millis();
  if(permitted()){
    if(now-heartbeat>WATCHDOG_MS){release("HEARTBEAT_TIMEOUT",true);return;}
    if(!freshImu()){release("IMU_STALE",true);return;}
    float ax=imu.data.accelX,ay=imu.data.accelY,az=imu.data.accelZ;
    float norm=sqrtf(ax*ax+ay*ay+az*az);
    if(!isfinite(norm)||norm<0.3f||norm>2.f){release("IMU_ACCEL_INVALID_OR_IMPACT",true);return;}
    // Coarse gravity-based trip, NOT an orientation estimator or balance loop.
    if(az/norm<cosf(TILT_TRIP_DEG*PI/180.f)){release("TILT_TRIP",true);return;}
  }
  if(now-lastUpdate<UPDATE_MS)return;lastUpdate=now;
  if(mode==STEPPING){
    phase=float((now-started)%cycleMs)/cycleMs;
    float ramp=fminf(1.f,float(now-started)/2000.f);
    for(byte side=0;side<2;side++){
      float p=phase+(side?0.5f:0.f);if(p>=1)p-=1;
      // Reuses alternating hip/knee concept from mimicked_walking. Pulse-space
      // excitation only: no foot trajectory, mass model or ground-contact claim.
      float hip=sinf(2*PI*p), knee=fmaxf(0.f,sinf(2*PI*p));
      for(byte k=0;k<2;k++){
        byte idx=2*side+k;Joint &q=cfg[idx];
        q.target=q.center+lroundf(q.direction*q.amplitude*ramp*(k?knee:hip));
      }
    }
  }
  for(byte k=0;k<4;k++)if(motors[k].attached()){
    Joint &q=cfg[k];
    if(q.target<q.low||q.target>q.high){release("TARGET_LIMIT",true);return;}
    q.output+=constrain(q.target-q.output,-SLEW_US_PER_TICK,SLEW_US_PER_TICK);
    motors[k].writeMicroseconds(q.output);
  }
}
void report(){
  uint32_t now=millis();if(now-lastState<100)return;lastState=now;
  // State, phase, actual attachment mask, target pulses and sent pulses.
  byte mask=0;for(byte j=0;j<4;j++)if(motors[j].attached())mask|=1<<j;
  Serial.print("CTRL1,");Serial.print(now);Serial.print(',');Serial.print(modeName());
  Serial.print(',');Serial.print(phase,4);Serial.print(',');Serial.print(mask);
  for(byte j=0;j<4;j++){Serial.print(',');Serial.print(cfg[j].target);}
  for(byte j=0;j<4;j++){Serial.print(',');Serial.print(cfg[j].output);}
  Serial.println();
}
void setup(){
  for(byte j=0;j<4;j++)pinMode(PINS[j],INPUT);
  setupImu();Serial.println("BIPED1 supported bench; STOP clears faults; configuration is RAM-only.");
}
void loop(){serviceMotors();serviceCommands();serviceImu();serviceMotors();report();}
