# BMI270 test - classic ESP32-WROOM-32

This is the test for the BMI270 board in your product screenshot. It is in its own Arduino sketch folder, so open `BMI270_Test.ino` here and upload directly. Keep the motor sketch in its separate sibling folder; Arduino compiles all .ino files in a sketch folder together.

## Wiring (disconnect USB and motor 12 V before changing wires)

| BMI270 breakout | ESP32 |
| --- | --- |
| VCC | 3.3 V |
| GND | GND |
| SDA | GPIO21 |
| SCL | GPIO22 |
| CS | 3.3 V |
| SDO | GND (expected address 0x68) |
| ASDA, ASCL, INT1, INT2 | Leave disconnected |

Use primary SDA/SCL, not auxiliary ASDA/ASCL. Header pins must be soldered securely; loose pins resting in holes are not reliable connections. Keep the motor drivers' external 12 V OFF for IMU testing. The sketch drives left ENABLE GPIO19 and right ENABLE GPIO33 HIGH and sends no STEP pulses. Each separate ENABLE line should retain its own external 10 kohm pull-up to 3.3 V.

## Upload

1. Arduino IDE Boards Manager: install **esp32 by Espressif Systems**.
2. Library Manager: search **SparkFun BMI270 Arduino Library**, author **SparkFun Electronics**, and install **1.0.3**. That version is already installed on this computer. Wire and SPI are bundled with the ESP32 package; no additional dependencies are required.
3. Open this folder's `BMI270_Test.ino`. Select **ESP32 Dev Module** and the USB COM port (previously COM7; confirm it is still correct).
4. Upload. If it waits at Connecting, hold BOOT until the upload begins, then release.
5. Open Serial Monitor at **115200 baud**, with **Newline** selected. Press EN/reset if you missed startup.

The startup scan lists detected addresses and checks 0x68 and 0x69 for chip ID **0x24**. It prefers 0x68 and warns if it must use 0x69. A BMI160 has a different chip ID and will be rejected. Initialization failures print diagnostics rather than made-up readings. After fixing wiring, reset to rescan.

## Test

Commands are complete, case-sensitive lines: `help`, `status`, `calibrate`, `cancel`.

- Flat and stationary: `|A|` should be near **9.81 m/s^2**. If the sensor Z axis points up, Z should be near +9.81 and X/Y near zero.
- Set the IMU down and send `calibrate`. Keep it stationary for the 2-second preparation and the 300 fresh samples (about 3 more seconds). Wait for completion. Stationary gyro values should then be near zero. Calibration averages gyro biases and subtracts them from later readings; biases are RAM-only. Motion/variance/read failures or a 10-second timeout abort calibration and preserve previous biases. Constant slow rotation can fool these checks, so keep it still.
- Tilt about sensor X, then Y: roll `R` and pitch `P` should respond. Conventions are roll=atan2(Ay,Az) and pitch=atan2(-Ax,sqrt(Ay^2+Az^2)), in degrees, with Z-up as the neutral pose. Follow sensor-axis markings; axes may differ from robot axes.
- Rotate by hand about each sensor axis: corresponding gyro `G` readings should respond and return near zero when stopped. These are angular rates, not rotation angles.

`A` is acceleration XYZ in m/s^2. `G` is bias-corrected gyro XYZ in degrees/second. `|A|` is acceleration magnitude. `R`/`P` are degrees. Sampling targets 100 Hz with output about 10 Hz; only data-ready, complete paired reads count as fresh. Failed reads are discarded. I2C runs at 100 kHz with a finite 20 ms timeout. UART output is buffered and telemetry can be skipped during congestion. The sampling/calibration loop has no delays or blocking averaging loops; setup/library initialization has required waits.

Accelerometer-only tilt works mainly when stationary or moving slowly. Linear acceleration, vibration and free fall invalidate the gravity assumption. This is not a complete balancing orientation estimator. No absolute yaw is reported: there is no magnetometer. The configured ranges are +/-2 g and +/-250 degrees/second; faster movement can clip.

## Implementation and verification

SparkFun library 1.0.3 wraps Bosch's BMI270 SensorAPI and performs the required initialization/configuration image upload and startup waits. The sketch sets and independently reads back both sensor configurations and checks initialization status. Runtime reads use Wire directly with exact byte-count checks, because library 1.0.3's I2C callback does not reject every short read. Data burst 0x0C..0x17 is acceleration XYZ followed by gyro XYZ, signed little-endian; scaling is 16384 LSB/g and 131.2 LSB/(degree/second). No installed library files are modified.

Sources:
- https://github.com/sparkfun/SparkFun_BMI270_Arduino_Library
- https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi270-ds000.pdf

The accompanying chat reports compilation results. Hardware identity, wiring, live readings, axis directions and calibration still require testing on the connected board; the sketch has not been uploaded by Codex.

