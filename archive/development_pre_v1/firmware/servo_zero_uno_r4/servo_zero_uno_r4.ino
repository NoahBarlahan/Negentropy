// Arduino UNO R4 Minima. Install the official Arduino Servo library.
// Signal pins D3,D5,D6,D9. EXTERNAL regulated 5-6 V servo power, shared GND.
// No IMU. No signals on boot. Only the selected servo is enabled.
#include <Servo.h>
#include <stdio.h>
#include <string.h>

constexpr byte SERVO_PINS[4]={3,5,6,9};
// Edit these after finding the mechanical reference for each joint.
constexpr int ZERO_US[4]={1500,1500,1500,1500};
constexpr int MIN_US=1100,MAX_US=1900; // Conservative starting limits, not measured travel.
Servo motors[4];
int active=-1,currentUs=1500,targetUs=1500;
bool watchdog=false,overflow=false;
unsigned long heartbeat=0,lastRamp=0;
char buffer[80];size_t used=0;

void stopOutputs(){
  for(byte i=0;i<4;i++){
    if(motors[i].attached())motors[i].detach();
    pinMode(SERVO_PINS[i],INPUT);
  }
  active=-1;
}
void moveSelected(int id,int us){
  if(id<0||id>3||us<MIN_US||us>MAX_US){Serial.println("ERR index 0..3; pulse 1100..1900 us");return;}
  if(active!=id){
    stopOutputs();
    motors[id].writeMicroseconds(us);
    motors[id].attach(SERVO_PINS[id],1000,2000);
    if(!motors[id].attached()){Serial.println("ERR servo attach failed");return;}
    active=id;currentUs=us; // First movement is not position-measured; it can jump.
    motors[id].writeMicroseconds(us);
  }
  targetUs=us;heartbeat=millis();
  Serial.print("OK ZERO ");Serial.print(id);Serial.print(' ');Serial.println(us);
}
void execute(const char* s){
  if(!strcmp(s,"STOP")){stopOutputs();Serial.println("OK PWM_OFF");return;}
  if(!strcmp(s,"PING")){heartbeat=millis();return;}
  if(!strcmp(s,"WATCHDOG ON")){watchdog=true;heartbeat=millis();Serial.println("OK WATCHDOG_ON");return;}
  if(!strcmp(s,"WATCHDOG OFF")){watchdog=false;Serial.println("OK WATCHDOG_OFF");return;}
  if(!strcmp(s,"HELP")){
    Serial.println("ZERO <0..3> <pulse_us>; CENTER <0..3>; SHOW; STOP; WATCHDOG ON/OFF; PING");
    Serial.println("Manual mode holds until STOP. Support robot; no servo power from UNO 5V pin.");return;
  }
  if(!strcmp(s,"SHOW")){
    for(byte i=0;i<4;i++){Serial.print(i);Serial.print(" configured_zero_us=");Serial.println(ZERO_US[i]);}
    Serial.print("active=");Serial.print(active);Serial.print(" requested_us=");Serial.println(targetUs);return;
  }
  int id,us;char extra;
  if(sscanf(s,"ZERO %d %d %c",&id,&us,&extra)==2){moveSelected(id,us);return;}
  if(sscanf(s,"CENTER %d %c",&id,&extra)==1){
    if(id<0||id>3){Serial.println("ERR index 0..3");return;}
    moveSelected(id,ZERO_US[id]);return;
  }
  Serial.println("ERR unknown command; type HELP");
}
void setup(){
  stopOutputs();Serial.begin(115200);
  unsigned long start=millis();while(!Serial && millis()-start<3000){}
  Serial.println("READY UNO_R4_ZERO PWM_OFF; type HELP. Manual hold; STOP releases servo.");
}
void loop(){
  while(Serial.available()){
    char ch=Serial.read();
    if(ch=='\n'){
      if(!overflow){buffer[used]='\0';execute(buffer);}
      used=0;overflow=false;
    }else if(ch!='\r' && !overflow){
      if(used<sizeof(buffer)-1)buffer[used++]=ch;
      else {overflow=true;used=0;stopOutputs();Serial.println("ERR line too long; PWM_OFF");}
    }
  }
  unsigned long now=millis();
  if(watchdog && active>=0 && now-heartbeat>3000){stopOutputs();Serial.println("INFO watchdog PWM_OFF");}
  if(active>=0 && now-lastRamp>=20){
    lastRamp=now;int difference=targetUs-currentUs;
    currentUs+=constrain(difference,-5,5);motors[active].writeMicroseconds(currentUs);
  }
}
