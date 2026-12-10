# Phase 2 IMU diagnostic

Self-contained sketch: open imu_test.ino or paste it into Arduino IDE. Select
ESP32 Dev Module. Install SparkFun BMI270 Arduino Library (tested at 1.0.3).
Keep wheel motor power OFF and support the chassis. GPIO 33 stays HIGH, STEP
25/27 stay LOW; joint PWM 18/19 holds 1500 us. No wheel motion or balance.

Wire: VCC 3V3, GND common, SDA 21, SCL 22, CS 3V3, SDO GND (0x68).
Use the main SDA/SCL pins, not auxiliary ASDA/ASCL.

Open Serial Monitor at 115200 baud, Newline, then press ESP32 RESET to see the
startup I2C scan, chip-ID and initialization results. Expected chip ID is 0x24
at 0x68; the test also tries 0x69. An address response alone is not a working IMU.

Live output prints accel XYZ in m/s2, gyro XYZ in deg/s, gravity magnitude and
accelerometer-only tilt. At rest upright, Z should be near +9.8 m/s2, X/Y near
zero, gyro near zero. Move the board and confirm readings change. Forward lean
should give positive pitch (X right, Y forward, Z up). This is not fused balance
telemetry and does not measure absolute yaw.

Commands: help, status, calibrate, cancel. Diagnostic calibration estimates gyro
bias in RAM only; it does NOT save Phase 2 balance calibration. Initialization,
read failures and missing fresh samples are reported rather than treated as data.

PlatformIO: build/upload environment imu_test from the Phase 2 folder. Close the
dashboard before opening Serial Monitor. Reupload calibration or balance firmware
after testing; this diagnostic does not speak the dashboard JSON protocol.
