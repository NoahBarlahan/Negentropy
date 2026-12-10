MIMICKED WALKING - UNO R4 MINIMA

Open mimicked_walking.ino in this folder. Separate sketch folder is required so
Arduino IDE does not combine its setup()/loop() with the zeroing sketches.
Board: Arduino UNO R4 Minima. Library: Servo by Arduino.

SIGNAL PINS: D2 left thigh; D3 left shin/knee; D4 right thigh; D5 right shin/knee.
Servo power must be external regulated 5-6 V with adequate current, common ground
to UNO GND. UNO itself may use USB. Do not power MG996Rs from the UNO 5V pin.

With the robot suspended and legs clear, first calibrate each joint's endpoints.
HIP_BACK_US / HIP_FORWARD_US / KNEE_STRAIGHT_US / KNEE_FLEX_US near the top are
provisional examples spanning 1100..1900 us, NOT measured mechanical limits.
Use the entire calibrated range of each joint; do not use a servo's hard stop as
an endpoint. Knee extension must not force the linkage past straight.
The reported 1570-us left reference was not assigned to a specific joint because
we do not yet know whether it belongs to the thigh or knee or its reference pose.

Direction: larger pulses move the left leg forward and the right backward.
Knee flexion normally moves the shin backward RELATIVE TO THE THIGH, so knee
pulse direction is opposite hip-forward direction on each side. If your knee
mounting differs, swap that knee's straight/flex endpoints before running.

Serial Monitor: 115200 baud, Newline.
RUN: move through a one-second entry, then loop continuously, left/right offset
by half a cycle. Knees extend during the support-like phase, flex during the
swing-like phase, and extend again toward the next forward placement.
STOP: detach ALL servos, releasing holding torque. Support the robot first.
A first attachment can still move suddenly toward 1500 us; actual shaft position
is unknown. Keep clear and support/disconnect mechanical loads as appropriate.

CYCLE_MS=1600 is one complete left+right cycle. Smaller values request faster
movement. There is no per-joint 5-us/20-ms calibration ramp during cycling;
20-ms position updates and smooth phase interpolation coordinate all four joints.
The motors' true speed, torque and current depend on the supply and mechanical
load; software cannot set 'full electrical power' or force a servo to keep up.
AUTOSTART=false by default. You can set true after checking endpoints if you want
it to loop on power-up without Serial Monitor. Manual RUN keeps looping until
STOP/reset/power removal. There is no communication watchdog in this demo.

This is a motion imitation, not a controller that balances or keeps feet on the
floor. No IMU, contact model, self-collision detection, joint feedback or measured
travel is available. It may fall or bind if operated unsupported or with wrong
limits. No code has been uploaded by the assistant.
