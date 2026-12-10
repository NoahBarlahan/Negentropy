# Version 1 — integrated biped bench program

All active Version 1 source, firmware, tests, launchers and new trial data live
here. Earlier development is preserved in `../archive/development_pre_v1/`;
older archives remain in `../archive/`. Paths in this guide are relative to
`version_1/`. No movement behavior changed during the folder reorganization.

```text
version_1/
  firmware/biped_bench_r4/   Combined supported-test firmware
  firmware/r4_bmi270_test/  Isolated IMU diagnostic baseline
  tools/biped_bench/        Dashboard, protocol and diagnostic fusion
  tests/bench/             Software tests
  data/biped_bench/         Local logs/settings (Git-ignored)
  run_biped_bench.bat       Dashboard launcher
  requirements.txt         Dashboard dependencies
  requirements-dev.txt     Test dependencies
```

This version makes calibration and supported motion observable. It does not
balance or claim autonomous walking. Start with the robot suspended, then try
supported floor contact only after joint calibration. STOP detaches servos and
releases torque. Use a support that catches the robot and a physical servo-power
switch; software cannot guarantee a stop if the MCU or I2C bus hangs.

## Power first

The user reports four MG996R servos powered from the R4's USB-fed 5 V pin. **Change
this before any powered joint test.** Use a regulated external servo supply at a
voltage supported by the actual servos, with current capacity for their combined
loaded/startup demands. The exact supply rating is still unresolved. Connect
servo supply ground to R4 ground; do not join the external positive rail to the
USB-fed R4 5 V rail. R4 can remain USB-powered. Power acknowledgment in software
is a user assertion, not voltage/current measurement.

[Arduino's power guidance](https://support.arduino.cc/hc/en-us/articles/360018922259-What-power-supply-can-I-use-with-my-Arduino-board)
also directs significant loads such as multiple servos to an external supply
with common grounds. No supply has been selected or hardware rewired by this task.

IMU wiring stays as in `firmware/r4_bmi270_test/README.md`: BMI270 3.3 V,
A4 SDA / A5 SCL through the I2C level shifter. Confirmed torso mounting is
**+X right, +Y forward, +Z up**. New motor pin mapping is D2 left thigh,
D3 left knee, D4 right thigh, D5 right knee, as requested. Older zeroing firmware
uses different pins; this version does not modify it.

## Upload and launch

1. Disconnect servo power. Close Serial Monitor and other serial programs.
2. Open `firmware/biped_bench_r4/biped_bench_r4.ino`. Leave `imu_sensor.h`
   alongside it. Select **UNO R4 Minima** and its COM port in Arduino IDE.
3. Install **SparkFun BMI270 Arduino Library**, **Servo** by Arduino, and
   **Arduino UNO R4 Boards** if missing. Verify, then Upload. Nothing moves at boot.
4. Run `version_1/run_biped_bench.bat` from Explorer. It prefers a local
   `version_1/.venv`, otherwise reuses `../.runtime/dashboard` (the existing
   shared Python environment), otherwise uses `py -3`. Tkinter and pyserial 3.5
   are required. To create a fresh environment, run these commands from
   `version_1/` in PowerShell:

   ```powershell
   py -3 -m venv .venv
   .\.venv\Scripts\python.exe -m pip install -r requirements.txt
   .\run_biped_bench.bat
   ```
5. Refresh ports, select the R4, and Connect. Expect LIVE sensor data and OFF
   controller telemetry. Connecting, loading a file and zeroing never arm motors.
   The IMU-only sketch is still available separately for isolation testing.

## Test in this order

1. **Sensor only:** leave servo power off. Confirm stationary |a| near 1 g and
   plausible rates. Warm up, keep still, then click gyro calibration. The button
   checks the most recent roughly 3 seconds; obvious motion/gaps reject it, but
   very slow rotation can fool it. Bias is host-side, memory-only, and does not
   alter raw readings or firmware trips. Zeroing changes only the display frame.
   The long cuboid edge follows Y. Quaternion fusion avoids Euler integration;
   Euler numbers can still become ambiguous near vertical tilt. Yaw drifts.
2. **Set narrow pulse limits:** 1500 µs references and 1400–1600 limits are
   placeholders, not measured safe positions. Adjust to known safe limits before
   powering. A first attachment goes directly to the reference pulse and can
   jump; later changes slew. Do not assume 1470–1570 is a calibrated reference.
3. **Single joint:** after replacing the servo supply, secure the support,
   switch on external servo power, Send configuration while OFF, and wait for
   each `OK CONFIG`. Check the external-power/support/mounting box and ARM.
   ARM alone leaves all joints detached. Select one joint and JOG to its
   reference, then try small 5–10 µs changes. Only this joint remains enabled.
   Record the straight/reference pose, actual direction and safe limits.
   STOP between joints. STOP clears power/mounting acknowledgments; recheck and
   ARM deliberately each time. A servo buzzing, binding or resetting the board
   is a reason to cut power and diagnose, not increase commands.
4. **Calibrate directions:** direction +1 means increasing pulse produces hip
   forward motion or knee flexion; use -1 for the opposite mounting. References
   must be physically consistent with the intended pose. Tick “Measured &
   direction checked” only after observing that joint. Measure pulse-to-angle
   mapping and loaded speed with marked joints and slow-motion video later.
   Those measurements are not inferred from commanded pulses.
5. **Supported stepping:** STOP, enter all four measured references/directions,
   start with small amplitudes such as 10–20 µs and a 4000–6000 ms cycle,
   then Send configuration. Save settings. ARM and Start supported STEP.
   All joints attach at their references, then a two-second amplitude ramp
   introduces alternating hip/knee motion. These are pulse-space excitations,
   adapted from the old mimicked walking concept, not calculated foot paths.
6. **One variable per trial:** change amplitude OR period OR one reference,
   keep the support and floor unchanged, and compare the log plus video. Stop
   to edit configuration; the dashboard checks firmware acknowledgments against
   the displayed values before JOG/STEP. It cannot tune hidden stale settings.

## What to look at

| Observation | Next check |
| --- | --- |
| IMU-only works, resets when joints start | External power voltage under load, current capacity, wiring/grounding; resets are not proof of a specific cause |
| Wrong joint or movement direction | D2–D5 routing, direction calibration, horn/reference pose |
| Target differs from sent pulse | Firmware slew limit is active; lower amplitude or slow cycle before judging the gait |
| Sent pulse changes but shaft does not follow | Video/measured angle, load, mechanical binding, backlash, supply; no position feedback exists |
| Tilt readout wrong while still | Physical sensor axes/mounting and display reference; zeroing is not mechanical calibration |
| Tilt noisy during impacts | Raw acceleration norm, mounting rigidity/vibration, dynamic acceleration contaminating gravity correction |
| Falls sideways despite plausible pitch motion | Four pitch joints provide no direct commanded lateral weight shift; evaluate mechanics/support |

Graphs show raw accel, raw gyro and target-minus-sent pulse. “Sent” is the
software pulse request; there is no shaft encoder measurement. Attachment mask
bits 0–3 correspond to the joint table. Gyro bias, quaternion orientation and
zero reference are host diagnostics, not onboard control inputs.

Every connection creates `data/biped_bench/<timestamp>.jsonl` with host monotonic
timestamps, initial settings, serial TX/RX, and calibration/zero events. Firmware
CONFIG acknowledgments capture the actual accepted settings, including later
edits. Settings persist only when Save is clicked and are loaded locally with
Load; they are not automatically sent or armed. Firmware calibration is RAM-only
and must be resent after reset. Record trial notes/video alongside each log.

## Safety and control limits

- R4 polls the sensors configured at 100 Hz and updates motor pulses every 20 ms.
  CTRL1 reports controller state at 10 Hz. There is no FIFO guarantee.
- Pulse slew is 2 µs per 20 ms update (nominal 100 µs/s). It limits software
  command changes, not measured servo speed, torque or attachment jumps.
- GUI heartbeats are sent every 200 ms only while its event loop is responsive.
  R4 releases outputs after 750 ms without PING. USB loss, a GUI stall and stale
  IMU data therefore lead to release when firmware is still running.
- IMU age above 100 ms, raw acceleration norm outside 0.3–2 g, or gravity-based
  tilt beyond 50° trips release and latches FAULT. Raw tilt may false-trip during
  motion or miss falls under acceleration; it is not a complete fall detector.
  Firmware trips use physical +Z up and ignore dashboard zeroing/gyro bias.
- STOP clears FAULT and acknowledgment flags. Recovery never resumes movement
  automatically. Extreme firmware/bus stalls can prevent these checks running.
- No onboard attitude fusion, pitch/rate balance gain, contact detection,
  CoM/velocity estimate, current monitor, shaft feedback or lateral controller
  exists in this version. The IMU affects motor enable/trips only.

## Assumptions to resolve before balance control

Thigh 66.32 mm and knee-axis-to-floor 41.38 mm were recorded previously. Shin
35.38 mm and 6 mm rounded foot radius remain assumptions. Total mass and CoM are
unknown: four servo masses alone omit prints, fasteners, wiring, support forces
and future supply/battery placement. No mass-dependent controller is built here.
Weigh the assembled robot and check the physical pose rather than labeling a
guess as a measurement. Slight forward CoM does not imply a universal backward
servo offset; the sign depends on joint/pose/contact geometry.

Keep the current knee branch initially. Compare alternate branches only after
calibration and clearance checks; neither is automatically stable. Keep the foot
surface constant during baseline trials. Removable thin grip pads are a later
controlled experiment; hot glue changes contact shape/radius and friction, and
more friction can also cause catching rather than a smooth step.

Next control milestone: confirm actual joint mapping/reference/speed and a
repeatable supported gait, then add a bounded, separately logged sagittal
pitch/rate correction using calibrated body axes. Roll has no direct actuator
in this layout. Continuous stepping alone does not establish balance.

## Validation

The user reports the preceding IMU-only sketch reads well on hardware. That
does not verify the new combined program. See the delivery message for the
actual compile/test results. No new upload, servo activation or hardware motion
was performed by the assistant. Hardware acceptance still includes power,
Servo/Wire coexistence, real packet rate, axis/sign checks, calibration,
watchdog disconnect, trip behavior and supported movement.

Executed checks: Arduino CLI compiled `arduino:renesas_uno:minima` successfully
using the installed core/libraries (83,964 bytes flash; 6,588 bytes RAM). Host
tests cover protocol rejection, settings bounds, quaternion timing/wrap/zero,
stationary calibration rejection, and mocked serial logging/heartbeat behavior.
Tk startup/render and Python syntax checks passed. A screenshot capture was
unavailable in this desktop session; full visual/hardware interaction remains
to be checked locally. The mocked transport test is not a physical disconnect test.

Code map: `firmware/biped_bench_r4/imu_sensor.h` is adapted from the working
IMU-only code; the `.ino` owns motor state/commands/trips. Host `core.py` owns
parsing/validation/fusion; `app.py` owns serial/logging/UI. Original calculated
walking and ESP32 bench programs remain separate. Do not run the old ESP32
Bench dashboard against this protocol.

Run tests from `version_1/` using the chosen environment:

```powershell
.\.venv\Scripts\python.exe -m pip install -r requirements-dev.txt
.\.venv\Scripts\python.exe -m pytest tests/bench -q
```

With the existing shared environment, substitute
`..\.runtime\dashboard\Scripts\python.exe` for `.\.venv\Scripts\python.exe`.
