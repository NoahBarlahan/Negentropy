# Phase 2 — fixed-joint balancing robot

Current firmware: **phase2-5**, build **phase2-keys-pd-1**. Read
[CONTROL.md](CONTROL.md) for body-balance PD, left-normal/right-inverted
directions, saved-gain migration, and the absence of position hold.

Phase 1 remains in `../balancing_rectanglestep_01_december_2026/balancer`.
This is a separate USB-supervised ESP32 controller and desktop dashboard. Both
MG996R joints start at 1500 us; a bounded dashboard slider can vary the mirrored
leg commands during wheel-based pitch balancing. No wireless, autonomous gait, wheel encoders, or joint feedback.
The controller is unproven on this robot. Build success does not establish balance.

## Wiring

| Connection | Left | Right |
| --- | --- | --- |
| A4988 STEP | GPIO 25 | GPIO 27 |
| A4988 DIR | GPIO 26 | GPIO 32 |
| A4988 ENABLE | GPIO 33 shared, LOW enables both | GPIO 33 shared |
| MG996R signal | GPIO 19 | GPIO 18 |
| MG996R center command | 1500 us | 1500 us |

Both A4988s: VDD/RESET/SLEEP to 3V3; MS1/MS2 to 3V3, MS3 to GND.
VMOT to 3S motor battery positive; adjacent power GND to battery negative.
Logic GND, battery negative, buck supply negative, and ESP32 GND are common.
1A/1B connect to one motor coil, 2A/2B to the other. Set driver current limits
for your motors, and fit local VMOT decoupling per the driver board instructions.
Never unplug motor coils while powered. Add a 10 kohm pull-up from shared ENABLE
to 3V3 to keep wheel drivers disabled while the ESP32 resets.

Servos: red to a regulated external servo supply sized for both MG996Rs;
brown/black to common ground, orange/yellow to the signal pins above. USB powers
the ESP32. Do not power the servos from ESP32 3V3. Keep a physical motor power
cutoff available. Disabling wheel drivers removes wheel holding torque.

BMI270: 3V3, GND, SDA 21, SCL 22, CS to 3V3, SDO to GND (address 0x68).
ASDA/ASCL and interrupt pins are unused. Physical axes: X right, Y forward, Z up.

## Setup and use

Open this folder in PlatformIO. It pins espressif32 6.12.0 / Arduino-ESP32 2.0.17,
esp32dev, SparkFun BMI270 1.0.3, and the default partition table.
From this folder with Python 3.12 and Tk installed:

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install platformio==6.1.18 -r dashboard\requirements.txt
.\.venv\Scripts\python.exe -m platformio run -e calibration -e balance
```

1. Support the robot mechanically. Disconnect wheel motor power, keep hands
   clear of joints, and check that both joint horns are mounted correctly at
   center. The firmware begins holding both centers on boot, including in
   calibration firmware. Centers and 1250-1750 us limits live in `include/model.h`.
   The height slider moves left/right symmetrically with a 100 us/s ramp. Support the chassis independently of servo torque.
2. Upload the `balance` firmware, replacing COM7 with the actual port:
   `.\.venv\Scripts\python.exe -m platformio run -e balance -t upload --upload-port COM7`.
3. Run `run_dashboard.bat` and connect at USB 115200. The manual pitch target is
   +5.5 degrees forward, even without a saved upright pose. Existing gyro bias is
   retained; without it, telemetry says gyro_bias_calibrated=false. Calibration
   can now run while disarmed in balance firmware: hold still, click Calibrate,
   wait for the candidate, then Save calibration. This does not change +5.5 degrees.
4. Normal firmware uploads retain saved gains. **Apply temporarily** is RAM only;
   **Save to robot** writes and reads back ESP32 storage. Wait for a confirmed save
   before resetting/uploading, and verify build phase2-keys-pd-1 after reconnecting.
   Settings use the stable pdonly1 key and migrate older records automatically.
5. With wheel power OFF, check the estimator: forward lean gives positive pitch
   error; while leaning forward rate is positive; shadow acceleration is positive.
   Backward lean gives opposite signs. Static upright pitch need not be exactly zero; it is compared to the
   manual +5.5-degree target. The positive pitch axis is negative sensor X rotation.
6. Secure the chassis with BOTH wheels lifted, then power wheel drivers. Test
   Left + and Right + separately. Each test commands 150 microsteps/s for at most
   one second, with a hard firmware cap of 200 microsteps/s. Both drivers energize
   because ENABLE is shared, but only the selected STEP output pulses. STOP ends
   a test immediately. Wait for healthy telemetry to requalify before another test.
7. Positive wheel motion must move the tire's bottom surface rearward relative
   to the chassis, which would drive the robot forward on the floor. If wrong,
   stop, change that wheel's inversion and Save directions, then retest. The confirmed defaults are left normal and right inverted.
8. Test STOP, USB disconnect/heartbeat loss, and tilt cutoff while physically
   secured. Servos should hold their last commanded pulse widths after wheel stops.
   Reset or loss of servo/ESP32 power cannot guarantee joint position holding.
9. For first balance attempts use a suitable support rig, wheels touching a clear
   surface, and explicit Arm near the calibrated pose. No automatic rearming.
   Startup values are Kp=2, arm window=8 degrees, fall=29 degrees, as requested.
   Earlier ideal balance validation used Kp=25, not this lower starting gain.
   Saved gain records are migrated without restoring the retired I/return terms. Verify build phase2-keys-pd-1
   in the restarted dashboard before applying any settings.
   Apply changes disarmed; Save applies and persists settings. Recheck correction
   signs before changing gains. Lifted-wheel tests cannot establish balance.

No manual verification buttons or attestations are required to arm.
Defaults are left normal and right inverted, as physically confirmed. The
dashboard never overwrites directions automatically; use Save directions explicitly.
Settings (`pdonly1`), directions (`directions2`), and gyro calibration
persist separately in the Phase 2 NVS namespace `phase2balance`. Compatibility ID
27020002 and axes metadata `right,forward,up` reject Phase 1 calibration backups.
Phase 1's `rectbalance` namespace is untouched.

## Control, telemetry, and timing

The complementary pitch estimator uses `atan2(-Ay, sqrt(Ax²+Az²))` and gyro rate
projected onto the negative X axis perpendicular to the calibrated gravity vector.
The 200 Hz on-device controller uses acceleration-output pitch PD and gyro-rate
filtering; see CONTROL.md. There is no angle-I, speed-return or position-return
term, no position state, and no commanded-distance cutoff. The robot can roll
while balancing; no encoder measures actual wheel motion. Wheel
diameter is 0.06985 m, circumference about 0.21944 m, with 1600 microsteps/revolution
(about 7291 microsteps/metre). COM is estimated 4-5 inches above the axle (nominal 0.1143 m);
see CONTROL.md for gain scaling and model limitations.

The STEP ISR uses Timer Group hardware timer 0 at a 10 us tick. Servo outputs use
LEDC channels 0/1 at 50 Hz, 16-bit duty (4915 counts, about 1499.94 us). LEDC's
timer is a separate peripheral from the STEP timer. There is no ESP32Servo library
timer allocator. Use the pinned framework; Arduino 3 is not a validated target.
Reference: [Espressif LEDC peripheral documentation](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/peripherals/ledc.html).

STEP minimum HIGH/LOW and DIR setup/hold are 10 us; enabling waits 2 ms before
pulses. No catch-up bursts. Verify actual servo and STEP waveforms under load.
Fresh IMU gaps over 15 ms, control schedule gaps over 7.5 ms, invalid reads, falls,
and watchdog faults stop wheel drive. The interrupt watchdog independently checks
control progress and host heartbeats; a wheel test additionally expires after one
second. Heartbeats arrive every 200 ms and expire after 750 ms. Stops require 100
new healthy samples before explicit rearming; they leave servo LEDC running.

Dashboard plots show pitch error (blue), pitch rate (green), and commanded velocity (orange).
Live control terms and CSV logs distinguish P, D, and requested/applied
acceleration. The dashboard explicitly labels position hold disabled. Speed, RPM,
step rate, and pulse counts are commands/outputs, never measured wheel motion.
Servo pulse widths are commands, never measured joint angles. Old telemetry is
marked stale. CSV logging includes test state and commanded servo widths.

Protocol remains bounded ASCII LF-terminated commands and newline JSON telemetry.
New disarmed-only commands: `directions <left_invert_0_or_1> <right_invert_0_or_1>`
(persists), `test <wheel_0_left_1_right> <signed_hz>` (nonzero, maximum 200).
During tests/armed operation,
ping, status, export, stop, disarm, and bounded healthy height commands are accepted.
Height commands are rejected during wheel tests/calibration. STOP supersedes pending
dashboard actions. The existing calibration, restore, set, and save_settings
commands remain available while stopped. The runtime `move <cm>` command requests a slow 1-50 cm forward test while
armed and near stationary, with pre-target braking and balance active. Distance
is estimated from issued pulses, not encoders; there is no queued travel.
The runtime `height <left_us>` command accepts 1250-1750 with mirrored right
output and fixed balance gains. See CONTROL.md before the first supported test.

## Checks

See [VALIDATION.md](VALIDATION.md) for actual results and limitations.
Run `python -m unittest discover -s tests -v` with dashboard requirements installed.
The forward-move model checks are in `tests/travel_test.cpp` and compile/run
with the same Zig command as model_test below, substituting the filename.
Native tests use Zig 0.13.0 (`python -m pip install ziglang==0.13.0`):

```powershell
$env:ZIG_GLOBAL_CACHE_DIR="$PWD\.zig-cache\global"
$env:ZIG_LOCAL_CACHE_DIR="$PWD\.zig-cache\local"
python -m ziglang c++ -std=c++11 -fno-exceptions -fno-rtti -nostdlib++ tests/model_test.cpp -o tests/model_test.exe
.\tests\model_test.exe
python -m ziglang c++ -std=c++11 -fno-exceptions -fno-rtti -nostdlib++ -Itests/stubs tests/firmware_test.cpp -o tests/firmware_test.exe
.\tests\firmware_test.exe
```

The native firmware harness includes the actual `src/main.cpp` with fake
peripherals. It checks control paths, not real interrupt latency or electrical
behavior. No hardware uploads are part of these checks.

## Diagnosing unhealthy IMU

The dashboard now displays `sensor_initialized`, decimal `imu_address` (104 =
0x68, 105 = 0x69), `health_count`, `not_ready`, raw `accel_xyz` in m/s2 and
`gyro_xyz` in deg/s. Firmware probes both addresses, accepting only chip ID 0x24.

- `sensor_initialized=False`: read `fault` for the exact startup stage that failed
  (chip ID, configuration upload, configuration readback, or power/status checks).
- Initialized but no changing data: inspect sample age, data-ready count and I2C
  errors. Increasing `not_ready` alone is normal between sensor updates.
- Changing values but health count repeatedly resets: inspect `dt_ms`, `age_ms`,
  acceleration magnitude and gyro readings. Health requires 100 consecutive valid
  samples, gravity magnitude between 5 and 15 m/s2, gyro magnitude on each axis
  below 240 deg/s, and no sample gap greater than 15 ms.
- Healthy but calibration rejected: the running mode must be `calibration`, the
  chassis upright and stationary, with wheel motor power off. Wait for the ready
  candidate before Save. Export backs up a saved record; it does not save a new
  candidate to the ESP32.

These changes require uploading the new firmware, as well as restarting the
updated dashboard. Printing values with the standalone diagnostic proves neither
200 Hz timing health nor compatibility with the dashboard protocol.


## Keyboard controls

Up/Down adjust mirrored leg pulses by 5 us (Reverse height keys swaps direction).
Right/Left request forward/backward Distance per click while armed and nearly
stationary. Click outside entry fields to use these shortcuts. Height can change
while disarmed or during travel. Servo speed + Set speed adjusts 10-500 us/s,
default 100; the ramp speed is not saved across resets. PID gains stay fixed.
