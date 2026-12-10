ONE SERVO ON D7 - CURRENT ZEROING SKETCH
Open firmware/servo_zero_d7/servo_zero_d7.ino in Arduino IDE.
Select UNO R4 Minima, upload, then Serial Monitor at 115200 baud with Newline.
Send just 1500 (not ZERO 0 1500). Adjust e.g. 1510. STOP releases the servo.
Only D7 is used. Nothing moves on boot. CENTER uses ZERO_US in the sketch.
Record the zero for each servo, STOP and switch servo power off before swapping
its wires. Test with linkage disconnected. The initial movement may jump.
Servo red needs external regulated 5-6V; ground goes to supply GND and UNO GND.
The UNO 5V pin is not the servo power source. UNO itself is USB powered.
Manual mode holds the last pulse until STOP, reset or power off. Commands are
not remembered after reboot; edit ZERO_US and re-upload to retain a reference.
The root zero_servos.bat uses the earlier indexed protocol, not this simple sketch.
