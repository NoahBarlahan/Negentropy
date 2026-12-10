// Arduino UNO R4 Minima: suspended motion demonstration, NOT a balance controller.
// Servo library by Arduino. External regulated 5-6V servo power, shared UNO GND.
// Serial Monitor: 115200 baud, Newline. RUN loops; STOP releases all joints.
#include <Servo.h>
#include <string.h>

// Order: left thigh, left shin/knee, right thigh, right shin/knee.
constexpr byte PINS[4]={2,3,4,5};
// Provisional bench endpoints, NOT verified mechanical limits! Calibrate each
// endpoint on supported hardware before using the complete range on assembled legs.
// Increasing pulse = left forward, right backward, as reported by the user.
constexpr int HIP_BACK_US[2]    ={1100,1900};
constexpr int HIP_FORWARD_US[2] ={1900,1100};
// Knee flexion swings the shin BACK relative to the thigh, opposite hip flexion.
// Swap a knee's STRAIGHT/FLEX entries if its mounting gives the opposite result.
constexpr int KNEE_STRAIGHT_US[2]={1900,1100};
constexpr int KNEE_FLEX_US[2]    ={1100,1900};
constexpr unsigned long CYCLE_MS=1600; // Full left+right cycle. Smaller = faster demands.
constexpr unsigned long UPDATE_MS=20;
constexpr bool AUTOSTART=false; // Set true only after checking endpoints and support.
constexpr unsigned long START_TRANSITION_MS=1000;

struct Pose {float phase,hip,knee;};
// hip: 0=rear, 1=forward. knee: 0=straight, 1=flexed.
// Touchdown -> support/extension -> push-off -> swing knee flexion -> extension.
const Pose POSES[]={
  {0.00f,1.00f,0.15f},
  {0.12f,0.90f,0.00f},
  {0.60f,0.00f,0.00f},
  {0.80f,0.65f,1.00f},
  {1.00f,1.00f,0.15f}
};
Servo joints[4];
bool running=false,discard=false;
unsigned long started=0,lastUpdate=0;
char command[32];byte used=0;

float smooth(float x){return x*x*(3.f-2.f*x);}
int blend(int a,int b,float amount){return (int)(a+(b-a)*amount+0.5f);}
void legTargets(float phase,int side,int &hip,int &knee){
  for(byte i=0;i<4;i++){
    if(phase<=POSES[i+1].phase){
      float t=smooth((phase-POSES[i].phase)/(POSES[i+1].phase-POSES[i].phase));
      float h=POSES[i].hip+(POSES[i+1].hip-POSES[i].hip)*t;
      float k=POSES[i].knee+(POSES[i+1].knee-POSES[i].knee)*t;
      hip=blend(HIP_BACK_US[side],HIP_FORWARD_US[side],h);
      knee=blend(KNEE_STRAIGHT_US[side],KNEE_FLEX_US[side],k);return;
    }
  }
}
void stopMotion(){
  running=false;
  for(byte i=0;i<4;i++){if(joints[i].attached())joints[i].detach();pinMode(PINS[i],INPUT);}
  Serial.println("STOPPED: holding torque released. Support robot.");
}
bool validLimits(){
  if(CYCLE_MS<400)return false;
  for(byte s=0;s<2;s++){
    int limits[]={HIP_BACK_US[s],HIP_FORWARD_US[s],KNEE_STRAIGHT_US[s],KNEE_FLEX_US[s]};
    for(byte i=0;i<4;i++)if(limits[i]<1000||limits[i]>2000)return false;
    if(HIP_BACK_US[s]==HIP_FORWARD_US[s]||KNEE_STRAIGHT_US[s]==KNEE_FLEX_US[s])return false;
  }
  return true;
}
void startMotion(){
  if(running)return;
  if(!validLimits()){Serial.println("ERR check configured limits and cycle duration.");return;}
  for(byte i=0;i<4;i++){
    joints[i].attach(PINS[i],1000,2000);
    if(!joints[i].attached()){stopMotion();Serial.println("ERR servo attach failed");return;}
    joints[i].writeMicroseconds(1500);
  }
  started=millis();lastUpdate=started;running=true;
  Serial.println("RUNNING: one-second entry, then continuous alternating motion.");
}
void execute(){
  command[used]='\0';
  if(!strcmp(command,"RUN"))startMotion();
  else if(!strcmp(command,"STOP"))stopMotion();
  else if(!strcmp(command,"HELP"))Serial.println("RUN or STOP. Pins 2,3,4,5 = L thigh,L knee,R thigh,R knee.");
  else Serial.println("Unknown command. Send RUN or STOP with Newline.");
}
void setup(){
  for(byte i=0;i<4;i++)pinMode(PINS[i],INPUT);
  Serial.begin(115200);
  unsigned long boot=millis();while(!Serial&&millis()-boot<3000){}
  Serial.println("MIMICKED WALKING - support robot; confirm endpoints; external servo power.");
  Serial.println("No IMU, ground-contact or balance control. Send RUN to loop, STOP to release.");
  if(AUTOSTART)startMotion();
}
void loop(){
  while(Serial.available()){
    char ch=Serial.read();
    if(ch=='\n'){if(!discard)execute();used=0;discard=false;}
    else if(ch!='\r'&&!discard){
      if(used<sizeof(command)-1)command[used++]=ch;
      else {discard=true;used=0;stopMotion();}
    }
  }
  unsigned long now=millis();
  if(!running||now-lastUpdate<UPDATE_MS)return;
  lastUpdate=now;
  unsigned long elapsed=now-started;
  bool entering=elapsed<START_TRANSITION_MS;
  float phase=entering?0.f:float((elapsed-START_TRANSITION_MS)%CYCLE_MS)/CYCLE_MS;
  float amount=entering?smooth(float(elapsed)/START_TRANSITION_MS):1.f;
  for(byte side=0;side<2;side++){
    float local=phase+(side==1?.5f:0.f);if(local>=1.f)local-=1.f;
    int hip=1500,knee=1500;legTargets(local,side,hip,knee);
    joints[side*2].writeMicroseconds(entering?blend(1500,hip,amount):hip);
    joints[side*2+1].writeMicroseconds(entering?blend(1500,knee,amount):knee);
  }
}
