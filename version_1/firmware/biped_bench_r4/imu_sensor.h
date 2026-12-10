#pragma once
// UNO R4 Minima IMU-only. Adapted from the inspected HITL-DT R4 test.
// Sensor service reused from the hardware-confirmed IMU-only sketch.
#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_BMI270_Arduino_Library.h>

BMI270 imu;
bool imuReady = false;
uint32_t lastPoll = 0, lastGood = 0, lastNotice = 0;

bool checked(const char *stage, int8_t result) {
  Serial.print("INFO "); Serial.print(stage);
  Serial.print(" result="); Serial.println((int)result);
  return result == BMI2_OK;
}

void setupImu() {
  Serial.begin(115200);
  uint32_t start = millis();
  while (!Serial && uint32_t(millis() - start) < 5000) {}
  Serial.println("INFO R4 Minima IMU-only; Motor outputs OFF at boot.");
  Serial.println("INFO A4=SDA A5=SCL via 5V/3.3V I2C level shifter; bus=100kHz.");
  Wire.begin();
  Wire.setClock(100000);
  bool present[2] = {false, false};
  unsigned found = 0;
  for (uint8_t address = 1; address < 127; ++address) {
    Wire.beginTransmission(address);
    uint8_t result = Wire.endTransmission();
    if (result == 0) {
      ++found;
      Serial.print("INFO I2C ACK 0x"); Serial.println(address, HEX);
      if (address == 0x68) present[0] = true;
      if (address == 0x69) present[1] = true;
    } else if (result != 2) {
      Serial.print("WARN I2C scan address=0x"); Serial.print(address, HEX);
      Serial.print(" status="); Serial.println(result);
    }
  }
  Serial.print("INFO Scan devices="); Serial.println(found);
  Serial.print("INFO 0x68="); Serial.print(present[0] ? "ACK" : "absent");
  Serial.print(" 0x69="); Serial.println(present[1] ? "ACK" : "absent");
  // ACK alone does not establish identity. Try both candidates if necessary.
  for (uint8_t i = 0; i < 2; ++i) {
    if (!present[i]) continue;
    Serial.print("INFO Initializing BMI270 at 0x"); Serial.println(0x68 + i, HEX);
    if (checked("beginI2C", imu.beginI2C(0x68 + i, Wire))) {
      imuReady = true;
      break;
    }
  }
  if (!imuReady) {
    Serial.println("ERR No BMI270 initialized. Check 3.3V, common GND, SDA/SCL, level shifter, SDO and CS pull-up. RESET retries.");
    return;
  }
  imuReady = checked("accel 100Hz", imu.setAccelODR(BMI2_ACC_ODR_100HZ));
  if (imuReady) imuReady = checked("gyro 100Hz", imu.setGyroODR(BMI2_GYR_ODR_100HZ));
  if (!imuReady) {
    Serial.println("ERR ODR configuration failed; not streaming. RESET retries.");
    return;
  }
  Serial.println("INFO SUCCESS; acceleration includes gravity; no calibration or fusion here.");
  Serial.println("INFO IMU1,t_us,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps");
  lastGood = lastNotice = micros();
}

void serviceImu() {
  if (!imuReady) return;
  uint32_t now = micros();
  if (uint32_t(now - lastPoll) < 1000) return;
  lastPoll = now;
  uint8_t status = 0;
  int8_t result = imu.getStatus(&status);
  if (result == BMI2_OK &&
      (status & (BMI2_DRDY_ACC | BMI2_DRDY_GYR)) == (BMI2_DRDY_ACC | BMI2_DRDY_GYR)) {
    // Host acquisition timestamp, not a synchronized sensor timestamp.
    uint32_t stamp = micros();
    result = imu.getSensorData();
    if (result == BMI2_OK) {
      lastGood = stamp;
      Serial.print("IMU1,"); Serial.print(stamp);
      Serial.print(','); Serial.print(imu.data.accelX, 5);
      Serial.print(','); Serial.print(imu.data.accelY, 5);
      Serial.print(','); Serial.print(imu.data.accelZ, 5);
      Serial.print(','); Serial.print(imu.data.gyroX, 4);
      Serial.print(','); Serial.print(imu.data.gyroY, 4);
      Serial.print(','); Serial.println(imu.data.gyroZ, 4);
    }
  }
  if (uint32_t(now - lastNotice) >= 1000000 &&
      (result != BMI2_OK || uint32_t(now - lastGood) >= 1000000)) {
    lastNotice = now;
    Serial.print("ERR No fresh sample or read failure; result="); Serial.println((int)result);
    Serial.println("ERR Check wiring/power; RESET after correcting. No stale sample emitted.");
  }
}
