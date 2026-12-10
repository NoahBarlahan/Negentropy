# Hardware tests

Open each sketch directly from its own folder in Arduino IDE:

- [Motor test](motor_test/motor_test.ino): two A4988-driven wheels, left ENABLE GPIO19 and right ENABLE GPIO33. [Instructions](motor_test/README.md).
- [BMI270 IMU test](BMI270_Test/BMI270_Test.ino): accelerometer, gyroscope, tilt and gyro calibration; keep motor 12 V off. [Instructions](BMI270_Test/README.md).

Both target ESP32 Dev Module and use Serial Monitor at 115200 baud with Newline selected. Upload one test at a time. Keep the sketches in separate folders so Arduino does not combine them. The obsolete BMI160 test has been removed.
