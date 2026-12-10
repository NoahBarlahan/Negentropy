# Rectanglestep balancing bench

This project is an initial, unproven controller for the classic ESP32-WROOM-32.
The existing `../tests` sketches remain unchanged. Use physical support during
all commissioning. No code has been uploaded and no hardware test is implied by
a successful build. Disabling removes holding torque; it does not catch a fall.

## VS Code setup

Open this `balancer` folder in VS Code. Install the PlatformIO IDE extension.
Use its terminal (`pio` should be available there), or install the pinned CLI:

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install platformio==6.1.18
.\.venv\Scripts\python.exe -m pip install -r dashboard\requirements.txt
.\.venv\Scripts\pio.exe run -e calibration -e balance
.\.venv\Scripts\python.exe dashboard\app.py
```

Python 3.12 with Tk support is recommended (Windows python.org installation).
The dashboard is a local desktop window, communicates only over USB, and needs
no web service or Wi-Fi. This repo's tested build uses `espressif32@6.12.0`
(Arduino-ESP32 2.0.17), SparkFun BMI270 library 1.0.3, default ESP32 partition
table, and the esp32dev board. The source also supports the Arduino 3 timer API.
`platformio.ini` pins the firmware dependencies; dashboard requirements pin
pyserial. Never run an erase-flash command unless you intend to delete NVS.

## Wiring and mechanical assumptions

| Signal | Left | Right |
| --- | --- | --- |
| STEP | 25 | 27 |
| DIR | 26 | 32 |
| ENABLE, active LOW | 19 | 33 |

Keep ENABLE lines separate, each pulled up to 3.3 V with its own 10 kohm resistor.
Driver VDD, RESET and SLEEP are 3.3 V, MS1/MS2 HIGH and MS3 LOW. VMOT uses external
12 V; USB powers ESP32. All grounds are common. Set current limits manually.
Never reconnect motor wires while powered. IMU: VCC 3.3 V, SDA 21, SCL 22, GND
common, CS 3.3 V, SDO GND, address 0x68. Leave ASDA/ASCL and INT pins disconnected.
Chip ID must be 0x24; initialization failure prevents arming.

Axes are +X forward, +Y left, +Z up. IMU must be rigidly attached to the chassis.
Calibration handles modest mounting tilt (gravity Z must remain >85% of its
magnitude), not arbitrary mounting/axis swaps. It cannot discover robot-forward
from gravity or compensate yaw misalignment. Check physical axis markings.

`include/model.h` holds wheel diameter **0.063119 m (2.485 in)**, 200 assumed full
steps/rev and 8 microsteps. Verify motor step angle. No gearing or encoders.
`src/main.cpp` holds pins and direction inversion: left true, right false: both reversed from the original motor test after the physical feedback-direction check. Change inversions only after a powered-off inspection
and repeat the single-wheel motor test before balancing.

## Calibration and saved reference

1. Keep motor **12 V OFF**. Build/upload the separate calibration target:

   ```powershell
   .\.venv\Scripts\pio.exe run -e calibration -t upload --upload-port COM7
   ```

2. Run the dashboard, select the actual USB COM port, and Connect. Closing any
   Arduino Serial Monitor first avoids port conflicts. Opening the port can reset
   the ESP32. Wait for healthy=true (100 consecutive fresh samples).
3. Hold the robot at its **intended upright balance pose**, not lying down. Being
   motionless alone does not mean mechanically balanced. Click Calibrate, keep
   absolutely still during 2 seconds preparation and 400 fresh samples (normally
   another 2–4 seconds). Slow constant rotation can fool stationary checks.
4. Wait for `calibration ready`, then click **Save calibration**. This explicitly
   replaces the old record. Click **Export calibration** to save `calibration.json`
   in this repo folder. Inspect/commit that file in VS Code if desired; no fake
   calibration file is supplied. Export is the saved record, not an unsaved candidate.
5. Disconnect the dashboard. Upload the balancing target with motor power off:

   ```powershell
   .\.venv\Scripts\pio.exe run -e balance -t upload --upload-port COM7
   ```

6. Reconnect. Calibration should still be valid. Both targets use the same
   partition table and NVS namespace `rectbalance`. Ordinary application uploads
   preserve NVS; full erase, different partition layout or replacing the ESP32 can
   remove it. Restore file explicitly imports a validated repo backup while disarmed.

There is no automatic recalibration. Clear calibration explicitly deletes the
record; missing, corrupt, or incompatible calibration prints **not calibrated**
and refuses to arm. A cancelled/rejected measurement retains the prior saved
record. Calibration firmware never creates the pulse timer and cannot arm.

The record stores version, compatibility ID, three gyro biases (deg/s), and
the upright gravity vector (m/s²), not three zeroed accelerometer readings.
The host backup adds axis/unit metadata and SHA-256 to detect file corruption.
Firmware checks finite values, pose/magnitude/bias ranges, schema/config ID,
and an FNV-1a checksum on the NVS blob. Restore validates the same physical bounds;
the host validates file metadata/hash before constructing the wire command.
Remounting/replacing the IMU requires explicit recalibration; software cannot
detect a physical remount. Increment COMPAT in both firmware and dashboard when
changing sensor configuration or axis conventions.

## Controller and sign checks — do these before arming

The control loop targets **200 Hz**, while telemetry targets 10 Hz. Complementary
fusion combines `atan2(-Ax,sqrt(Ay²+Az²))` with bias-corrected gyro rotation about
the calibrated lateral axis. The gravity reference is subtracted from fused pitch.
The derivative uses low-pass-filtered gyro rate, rather than differentiating
noisy angles. This is a pitch estimator, no absolute yaw. Large acceleration
and vibration still distort the accelerometer correction.

With +X forward/+Y left/+Z up, **forward lean is positive pitch**, positive gyro
Y is increasing forward lean, and positive wheel velocity moves the robot forward.
The error is measured pitch minus saved upright reference. Positive error or
positive pitch rate commands **forward acceleration** to move wheels beneath the
falling chassis. This sign convention intentionally differs from a generic
target-minus-measurement PID.

1. With 12 V OFF, connect balancing firmware to the dashboard. At the saved
   upright pose pitch should approximately equal target. Lean forward slightly:
   pitch-target, rate while leaning, and `shadow_accel` should become positive.
   Shadow output is a disarmed P+D diagnostic, not an operating motor command.
   Lean backward and verify the opposite. Resolve signs before enabling motors.
2. Use the existing motor test with wheels lifted to verify each positive wheel
   command moves its bottom surface toward the rear. Restore balancing firmware
   afterward and verify calibration remains valid. Never change wires live.
3. Verify STOP, disconnect, and fall cutoff while the robot is physically secured.
   A bench with both wheels unloaded cannot establish that the robot will balance.
4. For first balancing trials, constrain chassis travel with a suitable test rig,
   allow the wheels to contact a clear surface, support it near upright, and have
   a hardware 12 V cutoff accessible. Arm explicitly. Do short trials, stop,
   inspect logs, change one parameter while disarmed, then rearm explicitly.
   Do not test unattended or treat the software stop as a safety-rated device.

## Gains, limits and tuning

PID output is **wheel acceleration in m/s²**:

`a = Kp * pitch_error_rad + Ki * integral(error_rad dt) + Kd * filtered_rate_rad_s`

Acceleration integrates to commanded wheel velocity; speed and acceleration are
both limited and integral accumulation is inhibited when either saturates in
the same direction. Controller state resets on every disarm/arm/fault. These are
commands, not measured motor motion. The per-wheel timer does not apply the slow
5 RPM/s motor-test ramp; that would prevent timely corrections.

Starting values: Kp=25 m/s²/rad, Ki=0 m/s²/(rad*s), Kd=1.2 m/s²/(rad/s), speed
limit=0.6 m/s (~182 RPM, ~4841 STEP/s), acceleration limit=5 m/s² (~1513 RPM/s).
At COM height 0.0635 m, sqrt(g/h) is roughly 12.4 rad/s, or an 80 ms characteristic
fall time. Hence the 5 ms control target and rapid acceleration command. These
values are engineering starting assumptions, **not proven safe or sufficient**;
motor torque-speed curves, supply/current limits, unknown mass/inertia, tire grip,
and lost steps may prevent balancing. Reduce limits for supported sign testing;
too-low limits may also make recovery impossible.

Begin with Ki=0. Verify feedback direction first. If correction is too weak, adjust
Kp in small steps; if oscillatory, assess Kp/Kd, estimator delay, mechanics and
step loss together. Use Kd for damping. Add only a small Ki after repeatable short
PD trials, if justified by steady bias. Do not chase drift by blindly increasing
gains. Without encoders the robot cannot measure wheel velocity, detect stalls,
hold position, or reliably suppress long-term travel drift.

Other dashboard settings: fall cutoff 20°, arm window 4°, complementary-filter
time constant 0.5 s, gyro derivative-filter time constant 0.025 s. Ranges appear
beside the fields. Apply changes RAM only; Save applies then writes ESP32 NVS.
The arm/fall angle checks also include accelerometer roll relative to the saved
pose, so lying sideways cannot pass the pitch-only upright check. Arming also
requires acceleration near gravity and pitch rate under 10 degrees/second.
Settings persist independently of calibration. All settings/calibration writes
are disarmed-only so flash writes cannot interrupt active step timing.

## Runtime faults and pulse timing

The two independent STEP state machines run from a 10 microsecond hardware timer,
independent of main-loop I2C/UART. Actual edge timestamps enforce >=10 us STEP
HIGH/LOW and DIR setup/hold, exceeding A4988's requested 3 us margins. DIR changes
only while STEP LOW. First pulses wait >=2 ms after enabling. Timer quantization
and interrupt latency can stretch pulse intervals; no catch-up bursts occur.
Verify waveforms at the desired maximum frequency on hardware.

Fresh samples more than 15 ms apart, failed/short I2C reads, out-of-range sensor
values, control scheduling gaps >7.5 ms while armed, or exceeding the fall angle
disarm. A hardware-timer watchdog independently checks successful control updates
and the host heartbeat and immediately raises both ENABLEs if stale. A HIGH pulse
already in progress finishes its minimum width; no further rising edges occur.
Watchdog and fault events never rearm automatically. Correct the fault, allow
healthy readings to recover, return inside the upright window, and arm explicitly.
Every stop/fault resets health qualification: 100 new valid samples are required
before another explicit arm, preventing a buffered arm from undoing a watchdog.

Dashboard heartbeat is every 200 ms, firmware timeout 750 ms. Disconnect/closing
sends stop where possible. Cable removal, host crash or UI freeze eventually
removes heartbeat and disables drive. No promise is made that USB disconnect is
detected instantly. This default intentionally requires tethered supervision.
The ESP32 controller itself runs on-device, never in the dashboard.

## USB protocol

115200 baud, ASCII LF terminated, max 254 characters, case-sensitive. CRLF also
works. One bounded input line and a 32-byte per-loop receive budget. Invalid or
oversized frames are rejected; malformed frames disarm. Exact commands:

```text
ping
status
arm
stop
disarm
calibrate
cancel
save_cal
clear_cal
export
restore <version> <compat> <gx> <gy> <gz> <ax> <ay> <az>
set <kp> <ki> <kd> <max_mps> <max_mps2> <fall_deg> <arm_deg> <tau_s> <derivative_tau_s>
save_settings
```

Only ping/status/export/stop/disarm are accepted while armed. Numeric values must
be finite and within firmware bounds. Output is newline JSON: event, telemetry,
or calibration. Telemetry includes armed/healthy/calibrated state, angles/rates,
commanded wheel motion, sample age, dt and error/deadline counters. Old angles
remain visibly stale through sample age/healthy flags; they are not new readings.
Replies can supersede telemetry; host discards incomplete JSON. The dashboard
keeps one pending action, rejects a second, expires unsent actions after 250 ms,
and STOP supersedes any pending arm. No scripted motion queue exists.

Use one serial client at a time. CSV log toggle writes timestamped telemetry to
ignored `logs/`. Plot shows last 40 seconds: angle error and scaled commanded
velocity. Logging/plotting does not move the control loop to the host.

## Checks

```powershell
.\.venv\Scripts\python.exe -m pip install -r tests\requirements-dev.txt
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
.\.venv\Scripts\python.exe -m ziglang c++ -std=c++11 -fno-exceptions -fno-rtti -nostdlib++ tests\model_test.cpp -o tests\model_test.exe
.\tests\model_test.exe
.\.venv\Scripts\pio.exe run -e calibration -e balance
```

The native C++ checks exercise the actual firmware model: calibration validation,
axis signs, units, bias removal, saturation/anti-windup, reset and reversal limits.
Python checks cover record corruption, incompatible axes/configs, numeric/command
validation, dashboard arm prerequisites, pending-command bounds, stop priority,
disconnect and frozen-UI stop behavior using a fake serial port. These do not
verify physical dynamics, pulse waveforms, electrical faults, USB driver behavior
or IMU axis attachment. Actual build/test results are in `VALIDATION.md`.

References: [SparkFun BMI270 library/API](https://github.com/sparkfun/SparkFun_BMI270_Arduino_Library),
[Bosch BMI270 datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi270-ds000.pdf),
[ESP32 hardware timers](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/timer.html),
[ESP32 Preferences/NVS](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/preferences.html).

