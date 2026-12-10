// Arduino UNO R4 Minima: one servo signal on digital pin D7.
// Servo power: external regulated 5-6 V; supply GND connected to UNO GND.
// Install Servo by Arduino. Serial Monitor: 115200 baud, Newline.
#include <Servo.h>
#include <stdlib.h>
#include <string.h>

constexpr int SERVO_PIN=7;
constexpr int ZERO_US=1500; // Replace with your measured mechanical-zero pulse.
constexpr int MIN_US=1100,MAX_US=1900; // Initial bench limits, not measured travel.
Servo motor;
char line[32];size_t used=0;
bool overflow=false;
int currentUs=1500,targetUs=1500;
unsigned long lastRamp=0;

void stopServo(){if(motor.attached())motor.detach();pinMode(SERVO_PIN,INPUT);}
void execute(char* text){
  if(!strcmp(text,"STOP")){stopServo();Serial.println("Stopped: holding torque released.");return;}
  if(!strcmp(text,"HELP")){Serial.println("Enter pulse us, e.g. 1500; CENTER; STOP. One servo on D7.");return;}
  long pulse;
  if(!strcmp(text,"CENTER"))pulse=ZERO_US;
  else{
    char* end;
    pulse=strtol(text,&end,10);
    while(*end==' '||*end=='\t')++end;
    if(end==text||*end!='\0'){Serial.println("Enter a number such as 1500, CENTER, or STOP.");return;}
  }
  if(pulse<MIN_US||pulse>MAX_US){Serial.println("Not moved: enter 1100..1900 microseconds.");return;}
  if(!motor.attached()){
    motor.attach(SERVO_PIN,1000,2000);
    if(!motor.attached()){Serial.println("Servo attach failed.");return;}
    currentUs=(int)pulse;motor.writeMicroseconds(currentUs);
  }
  targetUs=(int)pulse;
  Serial.print("D7 target pulse: ");Serial.print(targetUs);Serial.println(" us");
}
void setup(){
  stopServo();Serial.begin(115200);
  unsigned long start=millis();while(!Serial && millis()-start<3000){}
  Serial.println("D7 single-servo zero tool. No movement until you send a pulse.");
  Serial.println("Enter 1500 to start. STOP before unplugging or swapping a servo.");
}
void loop(){
  while(Serial.available()){
    char ch=Serial.read();
    if(ch=='\n'){
      if(!overflow){line[used]='\0';execute(line);}
      used=0;overflow=false;
    }else if(ch!='\r'&&!overflow){
      if(used<sizeof(line)-1)line[used++]=ch;
      else{overflow=true;used=0;stopServo();Serial.println("Line too long; servo stopped.");}
    }
  }
  if(motor.attached() && millis()-lastRamp>=20){
    lastRamp=millis();currentUs+=constrain(targetUs-currentUs,-5,5);motor.writeMicroseconds(currentUs);
  }
}
