# Motor test - ESP32 / A4988

Open `motor_test.ino` in this folder directly in Arduino IDE. The BMI270 test is in its own sibling sketch folder. Install Espressif Systems' **esp32** board package if needed, select **ESP32 Dev Module** (classic ESP32-WROOM-32), select the USB port, and Upload. If upload waits for connection, hold BOOT until it connects. Open Serial Monitor at **115200 baud** with **Newline** or **Both NL & CR**. Opening the monitor may reset the ESP32; it always starts disabled. Type `help` if the startup message was missed. No extra libraries are required.

## Wiring and settings

| Signal | GPIO / connection |
| --- | --- |
| Left STEP / DIR | 25 / 26 |
| Right STEP / DIR | 27 / 32 |
| Left active-LOW ENABLE | 19; its own external 10 kohm pull-up to 3.3 V |
| Right active-LOW ENABLE | 33; its own external 10 kohm pull-up to 3.3 V |
| A4988 VDD | 3.3 V |
| RESET and SLEEP | Both held HIGH at 3.3 V |
| MS1 / MS2 / MS3 | HIGH / HIGH / LOW (1/8 stepping) |
| Both VMOT supplies | External 12 V |
| ESP32 power | Computer USB |
| Ground | ESP32, both drivers, and 12 V supply negative in common |

Keep GPIO19 and GPIO33 ENABLE lines separate; do not connect them together. Both drivers still enable/disable together in software. Change wiring only with USB and 12 V off.

Use each driver's documented motor-coil connections and local VMOT decoupling. Set current limits manually before testing; the sketch cannot set them. Never connect or disconnect a motor while driver power is on.

`FULL_STEPS_PER_REV = 200` assumes a 1.8-degree motor. NEMA 17 describes frame size, not step angle: check your motor specification and change this constant if needed. `MICROSTEPS = 8` must match the physical MS wiring. Direct drive means one motor revolution equals one wheel revolution.

STEP frequency = abs(wheel RPM) * FULL_STEPS_PER_REV * MICROSTEPS / 60.
With the defaults, 10 RPM is 266.67 pulses/s and 30 RPM is 800 pulses/s per motor. The default ramp is 5 RPM/s, so zero to 10 RPM takes about two seconds. The initial test speed is a named 10 RPM constant printed at startup; movement still requires an explicit numeric command. Maximum allowed command magnitude is 30 RPM.

## Test procedure

1. Lift and securely support the robot with both wheels clear of the table. Set hardware current limits before applying motor power. Keep the wheels lifted throughout testing.
2. Power USB and the drivers. Confirm that no sustained wheel rotation occurs at boot. Enter `status`: enabled should be no, with both targets and actual values zero.
3. Enter `left 10`. Only the left wheel should gradually accelerate to robot-forward. The right wheel receives no STEP pulses, but software enables both separate ENABLE outputs together, energizing both motors, so the stationary wheel can hold position. Enabling may cause a small alignment twitch.
4. Enter `stop`. The left wheel should ramp down over about two seconds, then both drivers disable. Wait for the stop before the next test. Enter `right 10` and repeat for the right wheel.
5. Verify forward polarity: at the bottom of each wheel, its surface should move toward the robot's rear for forward travel. Viewed from the two outer wheel faces, mirrored wheels normally appear to turn in opposite clockwise/counterclockwise senses. Defaults are LEFT_DIR_INVERT=false and RIGHT_DIR_INVERT=true, but wiring determines the real result. If one wheel is backward, send `disable`, turn off 12 V and unplug USB, change only that wheel's inversion constant, reconnect USB, upload, restore driver power, and repeat its single-wheel test. Do not swap live motor wires.
6. Enter `both 10`: both wheels should ramp toward robot-forward. Enter `both -10` while running: they should decelerate to zero before accelerating backward. Enter `spin 10`: left should run forward and right backward, each reversing through zero as necessary. Negative spin swaps these travel directions. With wheels lifted the chassis need not physically turn.
7. Enter `stop` and wait: both ramp to zero and disable. Run `both 10` again, then enter `disable`: drive is removed immediately, targets clear, and no further rising STEP edges are generated. `status` or `help` must not restart movement. Only a fresh motion command can restart it.
8. Try `both 31`, `both nan`, `left abc`, or `stop 10`: each is rejected without changing the current motion request. Use `stop` or `disable` to end an ongoing run; an invalid command does not stop it.

All commands are complete, case-sensitive lines:

```text
help
status
left <signedRPM>
right <signedRPM>
both <signedRPM>
spin <signedRPM>
stop
disable
```

`left` ramps the right wheel to zero, and `right` ramps the left to zero. Motion requests replace current targets immediately; there is no scripted motion queue. Sending zero for a single-wheel command or `both`/`spin` ramps both to zero and disables. Commands need a numeric argument: for example `both 10`, not `both`.

## Timing and limits

The independent polling pulse generators enforce at least 3 microseconds for STEP HIGH/LOW and DIR setup/hold. DIR changes only with STEP LOW. A nonblocking 2 ms guard follows enabling. SLEEP stays physically HIGH; software never puts the drivers to sleep. The [A4988 datasheet](https://www.pololu.com/file/0J450/A4988.pdf) specifies 1 microsecond minimum STEP HIGH/LOW, 200 ns DIR setup/hold, and 1 ms stabilization after leaving sleep.

`disable` immediately raises ENABLE. If a STEP pulse is already HIGH, the loop finishes its minimum HIGH time before lowering STEP; no additional rising edge is sent. Disabled motors can still coast, roll under gravity, or be moved mechanically. Disabling removes holding torque and is not a mechanical brake.

`status` reports signed target and actual **software ramp RPM**, enabled state, and both inversion settings. There are no encoders: actual wheel speed, stalls, lost steps, and mechanical stopping are not measured. Polling can stretch pulse intervals during CPU delays, so this is a low-speed wiring test, not precision motion control. Serial reads/writes are bounded and nonblocking; a newer reply can replace an older unsent reply during command flooding. Send one command at a time and wait for its reply.

No Wi-Fi, Bluetooth, IMU, balancing, or automatic boot motion is included. Bench operation and waveform timing still require verification on your hardware.



