// Standalone direction test: wheels MUST be lifted. Arduino-ESP32 2.x / 3.x.
#include <Arduino.h>
#include <Preferences.h>
// Self-contained copy of the Phase 2 direction record format.
constexpr uint32_t COMPAT=27020002;
struct Directions {
 uint32_t compat=COMPAT;
 uint8_t left=0,right=0;
};
bool valid(const Directions &d); // Explicit prototype for Arduino sketch preprocessing.
bool valid(const Directions &d){return d.compat==COMPAT&&d.left<=1&&d.right<=1;}
bool holdServos(){
#if ESP_ARDUINO_VERSION_MAJOR >= 3
 if(!ledcAttachChannel(18,50,16,0)||!ledcAttachChannel(19,50,16,1))return false;
 return ledcWrite(18,4915)&&ledcWrite(19,4915);
#else
 if(ledcSetup(0,50,16)==0||ledcSetup(1,50,16)==0)return false;
 ledcWrite(0,4915);ledcWrite(1,4915);
 ledcAttachPin(18,0);ledcAttachPin(19,1);
 return true;
#endif
}
Preferences store;
Directions directions;
const int stepPins[2]={25,27},dirPins[2]={26,32};
int mask=0,sign=1;
bool highPulse=false;
uint32_t started=0,edge=0;
char line[80];size_t used=0;bool bad=false;
void stopMotors(){
 digitalWrite(33,HIGH);mask=0;
 // Finish any pulse before changing direction on a later command.
 if(highPulse){delayMicroseconds(10);for(int p:stepPins)digitalWrite(p,LOW);highPulse=false;}
}
void startMotors(int selected,int direction){
 stopMotors();sign=direction;
 digitalWrite(26,(direction>0)!=bool(directions.left));
 digitalWrite(32,(direction>0)!=bool(directions.right));
 delayMicroseconds(10);mask=selected;started=micros();edge=started;
 digitalWrite(33,LOW);
 Serial.println("Running for 1 second; stop = immediate disable");
}
void command(String s){
 s.trim();s.toLowerCase();
 if(s=="stop"||s=="s"){stopMotors();return;}
 if(mask){Serial.println("STOP first before another command");return;}
 if(s=="fwd"||s=="forward")startMotors(3,1);
 else if(s=="back"||s=="backward")startMotors(3,-1);
 else if(s=="left+")startMotors(1,1);
 else if(s=="left-")startMotors(1,-1);
 else if(s=="right+")startMotors(2,1);
 else if(s=="right-")startMotors(2,-1);
 else if(s=="invert left")directions.left=!directions.left;
 else if(s=="invert right")directions.right=!directions.right;
 else if(s=="save"){
  struct Record{Directions value;uint32_t hash;} record{};
  record.value=directions;uint32_t h=2166136261UL;
  auto p=(const uint8_t*)&record.value;
  for(size_t i=0;i<sizeof(Directions);i++)h=(h^p[i])*16777619UL;
  record.hash=h;
  Serial.println(store.putBytes("directions",&record,sizeof(record))==sizeof(record)?"Saved directions for Phase 2 balance firmware":"SAVE FAILED");
 }else if(s!="status"){
  Serial.println("fwd/back = simulated lean; left+/left-/right+/right-; invert left; invert right; save; status; stop");
 }
 Serial.printf("Inversions: left=%d right=%d (save explicitly)\n",directions.left,directions.right);
}
void setup(){
 digitalWrite(33,HIGH);pinMode(33,OUTPUT);
 for(int i=0;i<2;i++){digitalWrite(stepPins[i],LOW);pinMode(stepPins[i],OUTPUT);pinMode(dirPins[i],OUTPUT);}
 Serial.begin(115200);
 // Same fixed center commands as Phase 2. LEDC is independent of wheel pulses.
 if(!holdServos()){Serial.println("Servo PWM initialization failed; reset to retry");while(true)delay(1000);}
 store.begin("phase2balance",false);
 struct Record{Directions value;uint32_t hash;} record{};
 if(store.getBytesLength("directions")==sizeof(record)&&store.getBytes("directions",&record,sizeof(record))==sizeof(record)){
  uint32_t h=2166136261UL;auto p=(const uint8_t*)&record.value;
  for(size_t i=0;i<sizeof(Directions);i++)h=(h^p[i])*16777619UL;
  if(h==record.hash&&valid(record.value))directions=record.value;
 }
 Serial.println("WHEELS LIFTED. fwd = forward lean: robot-forward drive, tire bottoms rearward. No IMU control.");
 command("help");
}
void loop(){
 // Never block waiting for serial input while generating pulses.
 for(int budget=0;budget<16&&Serial.available();budget++){
  char c=Serial.read();
  if(c=='\n'||c=='\r'){
   if(bad)stopMotors();else if(used){line[used]=0;command(String(line));}
   used=0;bad=false;
  }else if(c>=32&&c<=126&&used<sizeof(line)-1&&!bad)line[used++]=c;
  else {bad=true;stopMotors();}
 }
 if(!mask)return;
 uint32_t now=micros();
 if(uint32_t(now-started)>=1000000){stopMotors();Serial.println("Test complete");return;}
 if(highPulse&&uint32_t(now-edge)>=10){
  for(int p:stepPins)digitalWrite(p,LOW);highPulse=false;edge=micros();
 }else if(!highPulse&&uint32_t(now-started)>=2000&&uint32_t(now-edge)>=6657){
  for(int i=0;i<2;i++)if(mask&(1<<i))digitalWrite(stepPins[i],HIGH);
  highPulse=true;edge=micros();
 }
}
