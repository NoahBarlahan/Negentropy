# UNO R4 Minima BMI270 sensing test

Keep external servo power disconnected throughout this test. This sketch does
not attach servos, set servo pins, or accept movement commands. Disconnect power
before changing wiring. New work lives in Negentropy; no HITL-DT files were moved
or deleted by this task.

## Wiring

| UNO R4 Minima | Connection |
| --- | --- |
| 3.3 V | BMI270 VCC and level shifter LV reference |
| 5 V | Level shifter HV reference only |
| GND | BMI270 GND, level shifter GND, SDO |
| A4 / SDA | Shifter HV SDA channel; corresponding LV channel to sensor SDA |
| A5 / SCL | Shifter HV SCL channel; corresponding LV channel to sensor SCL |

Use a bidirectional open-drain I2C-compatible level shifter. Sensor-side pull-ups
must go to 3.3 V; controller-side pull-ups to 5 V. The breakout already has SDA/SCL
pull-ups: check the shifter's pull-ups too; do not blindly add more. The reported
CS pull-up should keep CS high for I2C; do not ground CS or connect it to 5 V.
SDO grounded selects 0x68; the sketch also checks 0x69. The exact breakout and
assembled wiring have not been electrically verified.

## Upload using Arduino IDE

1. USB-connect the R4 using a data-capable cable; leave servo power disconnected.
2. In Boards Manager install **Arduino UNO R4 Boards** by Arduino.
3. In Library Manager install **SparkFun BMI270 Arduino Library** by SparkFun.
4. Open `firmware/r4_bmi270_test/r4_bmi270_test.ino` in this repository.
5. Select **Tools > Board > Arduino UNO R4 Boards > Arduino UNO R4 Minima**,
   then its actual COM port under **Tools > Port**. Do not select UNO R3 or ESP32.
6. Click Verify, then Upload. Close any Python/dashboard connection first.
7. Open Serial Monitor at **115200 baud**. No command or line-ending setting is
   needed. Press RESET once after opening the monitor to see the full scan.
   If upload cannot find the board, double-tap RESET, reselect the bootloader
   port if it changes, and upload again.

Expected diagnostics: scan ACK at 0x68 (or 0x69), `beginI2C result=0`, both ODR
stages `result=0`, then `INFO SUCCESS` and lines such as:

```text
IMU1,1234567,0.00100,-0.00200,1.00000,0.0200,-0.0100,0.0300
```

Those numbers are illustrative, not measurements. Each data line has eight CSV
fields: prefix, uint32 R4 microseconds, acceleration X/Y/Z in **g**, then angular
velocity X/Y/Z in **degrees/second**. Timestamp wraps after about 71.6 minutes;
use unsigned differences. INFO/WARN/ERR lines are diagnostics, not samples.
Both sensor ODRs are set to 100 Hz; polling waits for both data-ready flags.
This is not FIFO capture and may skip samples under load. Measure actual rate.

## Hardware acceptance test

1. Leave the sensor still for 10 seconds. With marked +Z upward, expect roughly
   (0,0,+1) g and rates near zero with some bias/noise. Acceleration magnitude
   should be roughly 1 g in any stationary orientation.
2. Compare consecutive timestamps: typical spacing should be about 10,000 us,
   about 100 lines per second. Persistent gaps, frozen values, or ERR lines fail
   acceptance; an initialization message alone is insufficient.
3. Tilt each axis and rotate about each marked positive axis using the right-hand
   rule. Confirm gravity redistributes and the matching gyro responds/sign agrees.
4. Reset and reconnect USB and confirm scan/init/stream recover. Close one serial
   consumer before opening another.

No ACK: check rails, solder joints, swapped SDA/SCL, shifter channel mapping and
pull-ups. ACK but initialization fails: ACK is not proof of BMI270 identity;
check board type, CS, supply stability and library installation. Unexpected 0x69:
check SDO connection. A stall during scan can indicate a bus held low; disconnect
power and inspect wiring. After corrections, reset to rerun initialization.

## Reuse and next integration steps

The HITL-DT R4 sketch and Python visualizer were inspected. This sketch adapts
that R4 code and preserves its `IMU1` microsecond/g/deg-per-second protocol,
adding fallback initialization and stalled-data diagnostics. The source path
became unavailable before a dashboard copy could be made; the originals were
not modified by this task. Recover that dashboard separately when accessible.
Its inspected code uses quaternion accel/gyro fusion, stationary gyro bias
calibration and separate orientation zeroing, with sensor Y along the cuboid's
long edge. Preserve those behaviors. Relative yaw has no absolute heading
reference and drifts. The dashboard converts acceleration to m/s² for display.

Do **not** use `tools/test_imu.py` or the robot Bench dashboard for this stream
yet: `dashboard/bench_link.py` expects the older 10-field `IMU` millisecond
protocol and sends `IMU_START`. `bench_tools.ino` targets ESP32 pins/LEDC and is
not an R4 sketch. No parser was silently changed in this task.

The following is source assessment, not powered walking validation:

- `calculated_walking` implements table interpolation at 20 ms intervals,
  provisional angle-to-pulse mapping, pulse limit checks, and manual
  STAND/RUN/HOLD/STOP. Current nominal gait is 15 mm step, 3 mm lift, 1 s cycle.
- `mimicked_walking` implements alternating hip/knee pose interpolation and
  manual RUN/STOP. Both are open loop with no IMU feedback or contact sensing.
- Both walking sketches map D2/D3/D4/D5 to left thigh, left knee, right thigh,
  right knee. `servo_zero_uno_r4` instead uses D3/D5/D6/D9. Verify physical wiring
  and reconcile this mismatch before any powered servo test; no mapping changed.
- Calculated walking still assumes pulse/degree gains, joint reference pulses
  (including provisional left thigh 1570 us), geometry and masses. Calibrate
  physical joint direction, reference angles and safe limits first.
- After IMU acceptance: establish sensor-to-body axis mounting, gyro bias and
  gravity-aligned body reference. Port/reuse fusion on the controller with measured
  sample timing; display zeroing alone must not redefine the control reference.
- Proposed, **not implemented**: bounded pitch/rate corrections combined with
  gait phase, actuator saturation/rate limits, sensor-stale and fall handling,
  explicit arming and supported tuning. Dynamic acceleration/impacts can corrupt
  gravity tilt correction. IMU orientation alone does not reveal foot contact,
  body translation or achieved servo angles.
- Four sagittal hip/knee joints do not supply direct lateral/roll actuation.
  Forward gait plus an IMU does not establish lateral balance; assess mechanical
  support/actuation and contact sensing before claiming free-standing walking.
  `docs/BALANCING.md` describes an older wheeled Mega/RealSense robot and is not
  an implemented controller for this biped.

## Validation status

Source/API inspection only at creation. Compilation, upload, I2C electrical
behavior, actual rate, signs/noise and robot motion require verification.
No upload or hardware movement was performed. Do not treat historical compilation
claims in other README files as verification of this new sketch.

References: [SparkFun library API and units](https://github.com/sparkfun/SparkFun_BMI270_Arduino_Library/blob/main/src/SparkFun_BMI270_Arduino_Library.h),
[Arduino UNO R4 Minima documentation](https://docs.arduino.cc/hardware/uno-r4-minima/).
