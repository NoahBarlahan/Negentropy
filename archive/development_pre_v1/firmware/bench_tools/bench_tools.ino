// Arduino-ESP32 core 3.x. Library: SparkFun BMI270 Arduino Library.
// Bench tools ONLY. No PWM on boot. Confirm pins before enabling hardware.
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include "SparkFun_BMI270_Arduino_Library.h"

constexpr bool PIN_CONFIG_CONFIRMED = false; // Change after checking YOUR board.
constexpr int SERVO_PINS[4] = {25,26,27,14}; // Classic ESP32 examples, NOT universal.
constexpr int SDA_PIN=21, SCL_PIN=22;
constexpr uint8_t PWM_BITS=14;
BMI270 imu;
bool imuReady=false, streamIMU=false;
int activeServo=-1,currentPulse=1500,targetPulse=1500;
uint32_t lastHeartbeat=0,lastRamp=0,lastSample=0;
String command;
bool overflow=false;

void stopServos(){
  if(activeServo>=0){ledcDetach(SERVO_PINS[activeServo]);pinMode(SERVO_PINS[activeServo],INPUT);}
  activeServo=-1;
}
void pulse(int us){ledcWrite(SERVO_PINS[activeServo],(uint32_t)((uint64_t)us*((1UL<<PWM_BITS)-1)/20000));}
void startIMU(){
  if(!PIN_CONFIG_CONFIRMED){Serial.println("ERR confirm PIN_CONFIG_CONFIRMED first");return;}
  if(!imuReady){
    Wire.begin(SDA_PIN,SCL_PIN);Wire.setClock(100000);
    for(uint8_t address=0x68;address<=0x69;++address){
      Wire.beginTransmission(address);
      if(Wire.endTransmission()==0 && imu.beginI2C(address)==BMI2_OK){
        imuReady=true;Serial.printf("OK BMI270 initialized at 0x%02X\n",address);break;
      }
    }
  }
  if(!imuReady){Serial.println("ERR BMI270 init failed at 0x68 and 0x69; check 3.3V, GND, SDA/SCL, interface straps");return;}
  streamIMU=true;Serial.println("INFO IMU,t_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,pitch_deg,roll_deg");
}
void execute(String s){
  s.trim();
  if(s=="STOP"){stopServos();Serial.println("OK PWM_OFF");return;}
  if(s=="PING"){lastHeartbeat=millis();return;}
  if(s=="IMU_START"){stopServos();startIMU();return;}
  if(s=="IMU_STOP"){streamIMU=false;Serial.println("OK IMU_OFF");return;}
  if(s=="HELP"){Serial.println("INFO ZERO <0..3> <1000..2000 us>; STOP; PING; IMU_START; IMU_STOP");return;}
  int id,us;char extra;
  if(sscanf(s.c_str(),"ZERO %d %d %c",&id,&us,&extra)==2){
    if(!PIN_CONFIG_CONFIRMED){Serial.println("ERR confirm pins in firmware first");return;}
    if(id<0||id>3||us<1000||us>2000){Serial.println("ERR pulse/index out of bounds");return;}
    streamIMU=false;
    if(activeServo!=id){
      stopServos();
      if(!ledcAttach(SERVO_PINS[id],50,PWM_BITS)){Serial.println("ERR PWM attach failed");return;}
      activeServo=id;currentPulse=us; // Initial shaft angle is unknown; first movement may jump.
    }
    targetPulse=us;pulse(currentPulse);lastHeartbeat=millis();
    Serial.printf("OK ZERO %d %d\n",id,us);return;
  }
  Serial.println("ERR unknown command");
}
void setup(){Serial.begin(115200);command.reserve(96);Serial.println("READY BENCH_V1 PWM_OFF. Type HELP. Pins must be confirmed in source.");}
void loop(){
  while(Serial.available()){
    char ch=Serial.read();
    if(ch=='\n'){if(!overflow)execute(command);command="";overflow=false;}
    else if(ch!='\r' && !overflow){
      if(command.length()<95) command+=ch;
      else {overflow=true;command="";stopServos();Serial.println("ERR command too long; PWM_OFF");}
    }
  }
  uint32_t now=millis();
  if(activeServo>=0 && now-lastHeartbeat>3000){stopServos();Serial.println("INFO watchdog PWM_OFF");}
  if(activeServo>=0 && now-lastRamp>=20){
    lastRamp=now;currentPulse+=constrain(targetPulse-currentPulse,-5,5);pulse(currentPulse);
  }
  if(streamIMU && now-lastSample>=20){
    lastSample=now;
    if(imu.getSensorData()!=BMI2_OK){Serial.println("ERR BMI270 read failed");return;}
    float ax=imu.data.accelX,ay=imu.data.accelY,az=imu.data.accelZ;
    float pitch=atan2f(-ax,sqrtf(ay*ay+az*az))*180.f/PI;
    float roll=atan2f(ay,az)*180.f/PI;
    Serial.printf("IMU,%lu,%.5f,%.5f,%.5f,%.4f,%.4f,%.4f,%.3f,%.3f\n",
      (unsigned long)now,ax,ay,az,imu.data.gyroX,imu.data.gyroY,imu.data.gyroZ,pitch,roll);
  }
}
