// UNO R4 Minima, Servo by Arduino. Generated angle table: trajectory.h.
// External servo power and common GND. Supported/tethered open-loop experiment.
#include <Servo.h>
#include <math.h>
#include <string.h>
#include "trajectory.h"

constexpr byte PINS[4]={2,3,4,5}; // L thigh,L shin,R thigh,R shin.
// These pulses MUST correspond physically to STAND_Q in trajectory.h.
// 1570 is provisionally assigned to LEFT THIGH; move it if it was another joint.
// None of these are established angle calibrations. See README before RUN.
constexpr int STAND_US[4]={1570,1500,1500,1500};
constexpr float US_PER_DEGREE[4]={10.f,10.f,10.f,10.f}; // ASSUMED, measure two points.
constexpr int DIRECTION[4]={1,1,-1,-1}; // Positive model angles swing toward +forward.
constexpr int MIN_US[4]={1100,1100,1100,1100};
constexpr int MAX_US[4]={1900,1900,1900,1900};
constexpr unsigned long ENTRY_MS=100,STAND_ENTRY_MS=1000,UPDATE_MS=20;
float walkPhase=0.5f;
unsigned long phaseClock=0;
Servo motors[4];
enum Mode{OFF,ENTER_RUN,WALK,ENTER_STAND,HOLD};
Mode mode=OFF;
unsigned long entered=0,lastUpdate=0;
int currentUs[4]={1500,1500,1500,1500},entryUs[4];
char line[32];byte used=0;bool overflow=false;

bool pulseFor(byte joint,float q,int &us){
  us=(int)lroundf(STAND_US[joint]+DIRECTION[joint]*US_PER_DEGREE[joint]*(q-STAND_Q[joint]));
  return us>=MIN_US[joint]&&us<=MAX_US[joint];
}
void releaseAll(){
  for(byte j=0;j<4;j++){if(motors[j].attached())motors[j].detach();pinMode(PINS[j],INPUT);}
  mode=OFF;Serial.println("OFF: servos released; keep robot supported.");
}
bool validCalibration(){
  for(byte j=0;j<4;j++){
    if(!isfinite(US_PER_DEGREE[j])||US_PER_DEGREE[j]<=0 || (DIRECTION[j]!=1&&DIRECTION[j]!=-1))return false;
    if(MIN_US[j]<1000||MAX_US[j]>2000||MIN_US[j]>=MAX_US[j])return false;
    if(STAND_US[j]<MIN_US[j]||STAND_US[j]>MAX_US[j])return false;
    for(int k=0;k<FRAME_COUNT;k++){int us;if(!pulseFor(j,GAIT_Q[k][j]/100.f,us))return false;}
  }
  return true;
}
void enter(Mode requested){
  if(!validCalibration()){Serial.println("ERR calibration would exceed pulse limits; not started.");return;}
  if(mode==OFF){
    for(byte j=0;j<4;j++){
      motors[j].attach(PINS[j],1000,2000);
      if(!motors[j].attached()){releaseAll();Serial.println("ERR attach failed");return;}
      currentUs[j]=STAND_US[j];motors[j].writeMicroseconds(currentUs[j]);
    }
  }
  for(byte j=0;j<4;j++)entryUs[j]=currentUs[j];
  entered=millis();phaseClock=entered;walkPhase=0.5f;mode=requested;
  Serial.println("PROVISIONAL calibration: assumed shin length, stand pulses and pulse/degree mapping.");
}
void execute(){
  line[used]='\0';
  if(!strcmp(line,"RUN")){if(mode!=WALK&&mode!=ENTER_RUN)enter(ENTER_RUN);}
  else if(!strcmp(line,"STAND"))enter(ENTER_STAND);
  else if(!strcmp(line,"HOLD")){if(mode!=OFF)mode=HOLD;Serial.println("Holding last command; not balancing.");}
  else if(!strcmp(line,"STOP"))releaseAll();
  else Serial.println("Commands: STAND, RUN, HOLD, STOP. 115200 baud, Newline.");
}
void setup(){
  for(byte j=0;j<4;j++)pinMode(PINS[j],INPUT);
  Serial.begin(115200);
  unsigned long begin=millis();while(!Serial&&millis()-begin<3000){}
  Serial.println("Calculated small-step experiment. D2,D3,D4,D5. No automatic movement.");
  Serial.println("RUN: 15mm step, 3mm lift, 1s cycle, moving startup. STAND/HOLD/STOP.");
}
void loop(){
  while(Serial.available()){
    char ch=Serial.read();
    if(ch=='\n'){if(!overflow)execute();used=0;overflow=false;}
    else if(ch!='\r'&&!overflow){
      if(used<sizeof(line)-1)line[used++]=ch;
      else {overflow=true;used=0;releaseAll();}
    }
  }
  unsigned long now=millis();if(mode==OFF||mode==HOLD||now-lastUpdate<UPDATE_MS)return;
  lastUpdate=now;unsigned long elapsed=now-entered;int pulse[4];
  if(mode==ENTER_STAND){
    float a=fminf(1.f,float(elapsed)/STAND_ENTRY_MS);a=a*a*(3.f-2.f*a);
    for(byte j=0;j<4;j++)pulse[j]=(int)lroundf(entryUs[j]+(STAND_US[j]-entryUs[j])*a);
    if(elapsed>=STAND_ENTRY_MS)mode=HOLD;
  }else{
    // Oscillator advances immediately: no static RUN pose or stationary entry.
    float ramp=fminf(1.f,float(elapsed)/800.f);
    float duration=CYCLE_MS*(1.2f-.2f*ramp); // First steps 1.2s -> steady 1.0s.
    walkPhase+=float(now-phaseClock)/duration;phaseClock=now;
    while(walkPhase>=1.f)walkPhase-=1.f;
    float position=walkPhase*(FRAME_COUNT-1);
    int k=(int)position;float a=position-k;
    float blend=fminf(1.f,float(elapsed)/ENTRY_MS);blend=blend*blend*(3.f-2.f*blend);
    for(byte j=0;j<4;j++){
      float q=(GAIT_Q[k][j]+(GAIT_Q[k+1][j]-GAIT_Q[k][j])*a)/100.f;
      if(!pulseFor(j,q,pulse[j])){releaseAll();Serial.println("ERR pulse out of bounds; stopped.");return;}
      if(mode==ENTER_RUN)pulse[j]=(int)lroundf(entryUs[j]+(pulse[j]-entryUs[j])*blend);
    }
    if(mode==ENTER_RUN&&elapsed>=ENTRY_MS)mode=WALK;
  }
  for(byte j=0;j<4;j++){currentUs[j]=pulse[j];motors[j].writeMicroseconds(currentUs[j]);}
}
