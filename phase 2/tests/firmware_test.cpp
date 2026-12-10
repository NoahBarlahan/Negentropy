// Exercises actual command handlers and pulse ISR against simulated peripherals.
#include "../src/main.cpp"
#include <assert.h>
void send(const char *text){char line[256];strcpy(line,text);command(line);}
void ready(){healthy=true;healthCount=100;lastSample=heartbeatStamp=controlStamp=clockUs;}
int main(){
 Wire.registers[0]=0x24;Wire.registers[0x40]=0xA9;Wire.registers[0x41]=0;
 Wire.registers[0x42]=0xE9;Wire.registers[0x43]=3;
 Wire.registers[0x21]=1;Wire.registers[0x7D]=6;
 ADDRESS=0x68;assert(initIMU()&&ADDRESS==0x69); // alternate address used by working diagnostic
 Wire.registers[0x40]=0;assert(!initIMU());assert(strstr(imuInitReason,"readback mismatch"));
 Wire.registers[0x40]=0xA9;Wire.deviceAddress=0x68;ADDRESS=0x68;assert(initIMU());
 assert(settings.kp==2&&settings.window==8&&settings.fall==29);
 assert(!INVERT[0]&&INVERT[1]&&directions.left==0&&directions.right==1);
 pulseTimer=&timer;storageOK=true;servoOK=startServoHold();
 assert(servoPins[0]==18&&servoPins[1]==19);
 const int duty=duties[0];assert(duty==4915&&duties[1]==duty);
 ready();send("test 0 150");assert(testing&&!armed&&pins[33]==LOW);
 clockUs+=10000;controlStamp=heartbeatStamp=clockUs;pulseISR();
 assert(stepCounts[0]==1&&stepCounts[1]==0);
 send("directions 1 1");assert(!INVERT[0]&&INVERT[1]); // rejected during test
 send("arm");assert(!armed);send("stop");
 assert(!testing&&!armed&&pins[33]==HIGH&&duties[0]==duty&&duties[1]==duty);
 ready();send("directions 1 0");assert(INVERT[0]&&!INVERT[1]&&pulses[0].directionDirty);
 send("directions 0 1");assert(!INVERT[0]&&INVERT[1]);
 ready();send("test 1 -150");clockUs+=10000;controlStamp=heartbeatStamp=clockUs;pulseISR();
 clockUs+=20;pulseISR();assert(stepCounts[1]==1); // direction setup completed
 clockUs=testStamp+1000001;controlStamp=heartbeatStamp=clockUs;pulseISR();
 assert(!testing&&pins[33]==HIGH&&timerFault==3);disarm("test complete");
 ready();calibrated=true;calibration.az=G;gravity=G;pitch=0;pitchVelocity=0;
 // Arm directly without operator verification commands. Servo readiness still gates.
 servoOK=false;send("arm");assert(!armed);servoOK=true;
 send("arm");assert(armed&&pins[33]==LOW);
 send("directions 1 1");assert(!INVERT[0]&&INVERT[1]);
 clockUs+=750001;controlStamp=clockUs;pulseISR();assert(!armed&&pins[33]==HIGH&&timerFault==2);
 disarm("heartbeat lost");assert(!healthy);send("arm");assert(!armed);
 ready();send("arm");assert(armed);clockUs+=15001;heartbeatStamp=clockUs;pulseISR();assert(!armed&&pins[33]==HIGH&&timerFault==1);
 disarm("watchdog");assert(duties[0]==duty&&duties[1]==duty);
 ready();send("test 0 201");assert(!testing);send("test 0 0");assert(!testing);
 // A fresh sample updates motor output immediately, without receive/pumpTx.
 disarm("test reset");ready();pitch=targetPitch(calibration)+.02f;pitchVelocity=0;gravity=G;
 send("arm");assert(armed);
 Wire.registers[3]=0xC0;
 int16_t ay=-328,az=16384;
 Wire.registers[0x0E]=uint8_t(ay);Wire.registers[0x0F]=uint8_t(uint16_t(ay)>>8);
 Wire.registers[0x10]=uint8_t(az);Wire.registers[0x11]=uint8_t(uint16_t(az)>>8);
 clockUs+=5000;sample();assert(armed&&commandedHz>0&&controlStamp==clockUs);
 int previousHz=commandedHz;uint32_t previousStamp=controlStamp;
 Wire.registers[3]=0;clockUs+=1000;sample();
 assert(commandedHz==previousHz&&controlStamp==previousStamp);
 send("stop");assert(controller.velocity==0&&commandedHz==0);
 // Both older PID and return-controller layouts must be rejected.
 float originalKp=settings.kp;
 send("set 10 0 .7 .35 3 20 3 .5 .005");assert(settings.kp==originalKp);
 send("set 10 1.61 2 1 .35 3 29 8 .5 .005");assert(settings.kp==originalKp);
 send("set 2 1.61 .35 3 29 8 .5 .005");
 assert(settings.kp==2&&settings.window==8&&settings.fall==29);

 // New fall threshold: a fresh sample below 29 degrees stays armed;
 // exceeding it still stops drive. These are synthetic IMU samples only.
 ready();pitch=0;pitchVelocity=0;gravity=G;send("arm");assert(armed);
 Wire.registers[3]=0xC0;pitch=targetPitch(calibration)+28.9f*PI_F/180;
 clockUs+=5000;sample();assert(armed);
 pitch=targetPitch(calibration)+30.0f*PI_F/180;clockUs+=5000;sample();
 assert(!armed&&strstr(fault,"fall"));
 // Travel must not stop balance-only operation. A residual speed at zero
 // pitch/rate is allowed; there is no accumulated position or return term.
 ready();pitch=0;gravity=G;pitchVelocity=0;send("arm");assert(armed);
 controller.velocity=.1f;
 Wire.registers[3]=0xC0;
 for(int i=0;i<1000;i++){
   pitch=targetPitch(calibration);clockUs+=5000;heartbeatStamp=clockUs;sample();
   assert(armed);
 }
 send("stop");assert(controller.velocity==0);
 // A manual target is usable without saved bias calibration, while IMU
 // health remains mandatory. Calibration is now available without reflashing.
 calibrated=false;ready();pitch=targetPitch(calibration);pitchVelocity=0;gravity=G;
 send("arm");assert(armed);send("stop");
 ready();healthy=false;send("arm");assert(!armed);
 ready();send("calibrate");assert(collecting);send("cancel");assert(!collecting);
 calibrated=true;
 // Apply is temporary; Save must survive a simulated upload/reboot and
 // atomic set_save must persist exactly the newly supplied gains.
 send("set 18 .8 .25 2 29 8 .5 .01");assert(!settingsAreSaved());
 send("save_settings");assert(settingsAreSaved()&&strstr(tx,"settings saved"));
 settings=Settings{};loadSettings();assert(settings.kp==18&&settings.kd==.8f&&settingsAreSaved());
 send("set_save 21 1.1 .3 2.5 29 8 .5 .02");
 assert(settingsAreSaved());settings=Settings{};loadSettings();
 assert(settings.kp==21&&settings.kd==1.1f&&settings.derivativeTau==.02f);
 // The stable current key takes precedence over older saved gains.
 PreviousSettings prior={12,.4f,2,1,.2f,2,29,8,.5f,.01f};
 assert(save("pdstart2",prior));loadSettings();assert(settings.kp==21);
 storage.remove(SETTINGS_KEY);loadSettings();
 assert(settings.kp==12&&settings.kd==.4f&&settingsAreSaved());
 storage.remove(SETTINGS_KEY);storage.remove("pdstart2");
 assert(save("pdreturn1",prior));loadSettings();assert(settings.kp==12&&settingsAreSaved());
 storage.remove(SETTINGS_KEY);storage.remove("pdreturn1");
 PreviousPIDSettings pid={14,.6f,.9f,.2f,2,29,8,.5f,.01f};
 assert(save("rectpid1",pid));loadSettings();
 assert(settings.kp==14&&settings.kd==.9f&&settingsAreSaved());
 // Neither the reported byte count alone nor a corrupt record is a save ack.
 storage.failWrites=true;send("set_save 22 1 .3 3 29 8 .5 .01");
 assert(!settingsAreSaved()&&strstr(tx,"settings save failed"));storage.failWrites=false;
 storage.corruptWrites=true;send("save_settings");
 assert(!settingsAreSaved()&&strstr(tx,"settings save failed"));storage.corruptWrites=false;
 // Recovery and a fresh boot restore the last verified saved values.
 send("save_settings");assert(settingsAreSaved());
 settings=Settings{};loadSettings();assert(settings.kp==22&&settings.kd==1&&settingsAreSaved());
 txSize=txSent=0;telemetry();diagnosticTelemetry();assert(strstr(tx,"phase2-5")&&strstr(tx,"right_servo_us"));
 assert(strstr(tx,"\"angle_i_enabled\":false")&&strstr(tx,"error_deg")&&strstr(tx,"\"position_hold_enabled\":false"));
 assert(strstr(tx,"\"settings_saved\":true")&&strstr(tx,"\"atomic_settings_save\":true"));
 assert(strstr(tx,"\"manual_target\":true")&&strstr(tx,"\"target_deg\":5.500"));
 assert(strlen(tx)<sizeof(tx)-1&&tx[strlen(tx)-2]=='}');
 assert(strstr(tx,"phase2-keys-pd-1"));
 assert(strlen(tx)*5<BAUD/10); // full frame at 5 Hz fits 8N1 link budget
 // Mirrored height changes work while balancing, are bounded and do not
 // mutate the pitch target, gains or persistent settings.
 ready();pitch=targetPitch(calibration);pitchVelocity=0;gravity=G;send("arm");assert(armed);
 Settings beforeHeight=settings;
 send("height 1249");assert(!heightMoving&&heightTargetLeftUs==1500);
 send("height 1751");assert(!heightMoving);
 send("height 1500 extra");assert(!heightMoving);
 send("height 1750");assert(heightMoving&&servoLeftUs==1500);
 for(int i=0;i<125;i++){
   clockUs+=20000;lastSample=heartbeatStamp=clockUs;
   uint32_t before=clockUs;updateHeight();assert(clockUs==before);
   assert(servoLeftUs>=1250&&servoLeftUs<=1750&&servoLeftUs+servoRightUs==3000);
 }
 assert(armed&&!heightMoving&&servoLeftUs==1750&&servoRightUs==1250);
 assert(memcmp(&beforeHeight,&settings,sizeof(Settings))==0&&settingsAreSaved());
 assert(fabsf(targetPitch(calibration)*180/PI_F-5.5f)<1e-5f);
 send("height 1250");clockUs+=20000;lastSample=heartbeatStamp=clockUs;updateHeight();
 int heldLeft=servoLeftUs;send("stop");assert(!heightMoving&&heightTargetLeftUs==heldLeft);
 clockUs+=20000;updateHeight();assert(servoLeftUs==heldLeft);
 // Heartbeat/stale-data loss cancels movement without recentering or resuming.
 ready();send("height 1250");assert(heightMoving);
 clockUs+=HEARTBEAT_US+1;lastSample=clockUs;updateHeight();assert(!heightMoving&&servoLeftUs==heldLeft);
 ready();send("height 1250");clockUs+=STALE_US+1;heartbeatStamp=clockUs;updateHeight();assert(!heightMoving);
 ready();collecting=true;send("height 1500");assert(!heightMoving);collecting=false;
 ready();testing=true;send("height 1500");assert(!heightMoving);testing=false;
 ready();healthy=false;send("height 1500");assert(!heightMoving);
 ready();txSize=txSent=0;telemetry();diagnosticTelemetry();
 assert(strstr(tx,"height_control")&&strstr(tx,"height_available")&&strstr(tx,"height_target_left_us"));
 assert(strlen(tx)*5<BAUD/10);
 // Travel is explicit, one at a time, and requires armed near-rest balance.
 send("move 5");assert(!travel.active);
 ready();pitch=targetPitch(calibration);pitchVelocity=0;gravity=G;send("arm");assert(armed);
 controller.velocity=0;
 send("move nan");assert(!travel.active);send("move 51");assert(!travel.active);
 heightMoving=true;send("move 5");assert(travel.active);send("stop");
 ready();pitch=targetPitch(calibration);send("arm");assert(armed);
 send("move 5");assert(travel.active&&fabsf(travel.goal-.05f)<1e-6f);
 send("move 10");assert(fabsf(travel.goal-.05f)<1e-6f);
 send("height 1500");assert(heightMoving);
 // Issued signed STEP deltas produce a wheel-circumference distance estimate.
 signedSteps[0]=travelStartSteps[0]+100;signedSteps[1]=travelStartSteps[1]+100;
 clockUs+=5000;heartbeatStamp=clockUs;Wire.registers[3]=0xC0;sample();
 assert(armed&&travel.active&&fabsf(travelPosition-100/hz(1))<1e-6f);
 assert(fabsf(controller.requestedAcceleration-(controller.pTerm+controller.dTerm+controller.motionTerm))<1e-5f);
 send("stop");assert(!armed&&!travel.active&&controller.motionTerm==0);
 txSize=txSent=0;telemetry();diagnosticTelemetry();
 assert(strstr(tx,"move_control")&&strstr(tx,"move_state"));
 assert(strlen(tx)*5<BAUD/10);
 ready();pitch=targetPitch(calibration);pitchVelocity=0;gravity=G;send("arm");controller.velocity=0;
 send("move -5");assert(travel.active&&travel.goal<0);
 send("height 1600");assert(heightMoving); // Height stays available during travel.
 send("height_speed 300");assert(heightSpeedUsS==300);
 send("height_speed 501");assert(heightSpeedUsS==300);
 send("height_speed 9");assert(heightSpeedUsS==300);
 int beforeSpeed=servoLeftUs;clockUs+=20000;lastSample=heartbeatStamp=clockUs;updateHeight();
 assert(abs(servoLeftUs-beforeSpeed)<=6);
 send("stop");assert(!travel.active&&!heightMoving);
 txSize=txSent=0;telemetry();diagnosticTelemetry();assert(strstr(tx,"arrow_control"));
 assert(strlen(tx)*5<BAUD/10);
 puts("firmware checks passed: shared enable, selected pulses, inversion, direct arming, timeout, heartbeat, watchdog, servo hold, telemetry");
}
