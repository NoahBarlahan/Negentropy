/* imu_test.ino -- classic ESP32-WROOM-32, BMI270 breakout.
   Library Manager: install "SparkFun BMI270 Arduino Library" by SparkFun
   Electronics (tested with 1.0.3). Espressif ESP32 board package includes Wire.
   Select ESP32 Dev Module. Serial Monitor: 115200, Newline.

   VCC=3.3V, GND=GND, SDA=21, SCL=22, CS=3.3V, SDO=GND (0x68).
   ASDA/ASCL and INT1/INT2 disconnected. Keep motor driver 12V OFF.
   Both A4988s disabled: shared ENABLE=33. No STEP pulses.
   Commands: help, status, calibrate, cancel. Calibration is explicit, not at boot.
   Keep stationary: 2 seconds preparation + 300 fresh samples (~3 seconds).

   Library handles Bosch initialization/config-image upload. Runtime reads use
   Wire directly with exact byte-count checks because library 1.0.3's read
   callback does not reject all short reads. Bosch register/scaling reference:
   https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi270-ds000.pdf
   Roll/pitch are accelerometer-only, reliable mainly at rest/slow movement.
   This is not a complete balancing estimator and does not report absolute yaw.
*/
#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_BMI270_Arduino_Library.h>
#include <math.h>
#include <stdarg.h>
#include <string.h>

constexpr uint8_t LEFT_ENABLE_PIN = 33, RIGHT_ENABLE_PIN = 33;
constexpr int SDA_PIN = 21, SCL_PIN = 22;
constexpr uint32_t SERIAL_BAUD = 115200, I2C_HZ = 100000;
constexpr uint16_t I2C_TIMEOUT_MS = 20;
constexpr uint8_t EXPECTED_ADDRESS = 0x68, ALTERNATE_ADDRESS = 0x69;
constexpr uint8_t EXPECTED_CHIP_ID = 0x24;
constexpr uint8_t REG_CHIP_ID = 0x00, REG_ERROR = 0x02, REG_STATUS = 0x03;
constexpr uint8_t REG_ACC_DATA = 0x0C, REG_INTERNAL_STATUS = 0x21;
constexpr uint8_t REG_ACC_CONF = 0x40, REG_ACC_RANGE = 0x41;
constexpr uint8_t REG_GYR_CONF = 0x42, REG_GYR_RANGE = 0x43;
constexpr uint8_t REG_POWER_CONF = 0x7C, REG_POWER_CTRL = 0x7D;
constexpr uint8_t BOTH_DATA_READY = BMI2_DRDY_ACC | BMI2_DRDY_GYR;
constexpr uint8_t ACC_RANGE_2G = BMI2_ACC_RANGE_2G;
constexpr uint8_t GYR_RANGE_250_DPS = BMI2_GYR_RANGE_250;
constexpr uint8_t ACC_ODR = BMI2_ACC_ODR_100HZ, GYR_ODR = BMI2_GYR_ODR_100HZ;
constexpr float ACC_LSB_PER_G = 16384.0f, GYR_LSB_PER_DPS = 131.2f;
constexpr float GRAVITY = 9.80665f, RAD_TO_DEGREES = 57.2957795f;
constexpr uint32_t POWER_UP_MS = 20, FILTER_SETTLE_MS = 100;
BMI270 imu;
constexpr uint32_t SAMPLE_HZ = 100, PRINT_HZ = 10;
constexpr uint32_t SAMPLE_US = 1000000 / SAMPLE_HZ, PRINT_MS = 1000 / PRINT_HZ;
constexpr uint32_t CAL_PREP_MS = 2000, CAL_TIMEOUT_MS = 10000;
constexpr uint16_t CAL_SAMPLES = 300;
constexpr float CAL_MAX_STD_DPS = 0.5f, CAL_MAX_RATE_DPS = 10.0f;
constexpr float CAL_GRAVITY_TOLERANCE = 1.0f;
constexpr size_t COMMAND_SIZE = 32, TX_SIZE = 768, SERIAL_BUDGET = 32;

uint8_t sensorAddress = EXPECTED_ADDRESS;
bool sensorReady = false, fresh = false;
float acceleration[3] = {}, gyroRaw[3] = {}, bias[3] = {};
float magnitude = 0, roll = 0, pitch = 0;
uint32_t sampleAt = 0, printAt = 0, warningAt = 0;
uint32_t readErrors = 0, notReadyCount = 0, goodSamples = 0;
char commandLine[COMMAND_SIZE], tx[TX_SIZE];
size_t commandLength = 0, txLength = 0, txSent = 0;
bool commandOverflow = false;
bool calibrating = false;
uint32_t calibrationAt = 0;
uint16_t calibrationCount = 0;
double sums[3] = {}, squares[3] = {};

// Runtime output is buffered so UART transmission does not block sampling.
// Telemetry is dropped when a message is pending; commands replace old output.
void message(const char *format, ...) {
  va_list args;
  va_start(args, format);
  vsnprintf(tx, sizeof(tx), format, args);
  va_end(args);
  txLength = strlen(tx);
  txSent = 0;
}
void serviceTx() {
  int available = Serial.availableForWrite();
  if (available <= 0) return;
  size_t n = txLength - txSent;
  if (n > (size_t)available) n = available;
  if (n > SERIAL_BUDGET) n = SERIAL_BUDGET;
  if (n) txSent += Serial.write((const uint8_t *)tx + txSent, n);
}
bool readRegisters(uint8_t address, uint8_t reg, uint8_t *data, size_t count) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  size_t received = Wire.requestFrom(address, count, true);
  if (received != count) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (size_t i = 0; i < count; ++i) data[i] = Wire.read();
  return true;
}
void wiringHelp() {
  Serial.println("No usable BMI270 readings. Check:");
  Serial.println("VCC=3.3V; GND common; SDA=21; SCL=22 (not auxiliary SDA/SCL).");
  Serial.println("CS must stay at 3.3V for I2C; SDO=GND selects 0x68 (HIGH=0x69).");
  Serial.println("Check loose wires and SDA/SCL pull-ups to 3.3V on your breakout.");
  Serial.println("ID must be 0x24. BMI160 (0xD1) and MPU6050 need different code.");
  Serial.println("Power off USB before rewiring; keep motor 12V OFF; then reset.");
}
void scanBus() {
  Serial.println("I2C scan (7-bit addresses 0x08..0x77):");
  unsigned found = 0, errors = 0;
  for (uint8_t address = 0x08; address <= 0x77; ++address) {
    Wire.beginTransmission(address);
    uint8_t result = Wire.endTransmission(true);
    if (result == 0) { Serial.printf("  Device at 0x%02X\n", address); ++found; }
    else if (result != 2) ++errors; // Address NACK is normal during a scan.
  }
  Serial.printf("Scan: %u device(s), %u other bus error(s).\n", found, errors);
}
bool identify() {
  bool found = false;
  const uint8_t addresses[] = {EXPECTED_ADDRESS, ALTERNATE_ADDRESS};
  for (uint8_t address : addresses) {
    uint8_t id = 0;
    if (!readRegisters(address, REG_CHIP_ID, &id, 1)) {
      Serial.printf("0x%02X: chip-ID read failed.\n", address);
    } else {
      Serial.printf("0x%02X: chip ID 0x%02X%s\n", address, id,
                    id == EXPECTED_CHIP_ID ? " (BMI270)" : " (NOT BMI270)");
      if (id == EXPECTED_CHIP_ID && !found) { sensorAddress = address; found = true; }
    }
  }
  if (found && sensorAddress != EXPECTED_ADDRESS)
    Serial.println("Using 0x69; check SDO wiring because GND should select 0x68.");
  return found;
}
bool checkRegister(uint8_t reg, uint8_t expected) {
  uint8_t value = 0;
  if (!readRegisters(sensorAddress, reg, &value, 1)) return false;
  if (value == expected) return true;
  Serial.printf("Register 0x%02X: expected 0x%02X, got 0x%02X.\n", reg, expected, value);
  return false;
}
bool initializeSensor() {
  // SparkFun bundles Bosch's BMI270 SensorAPI, including the required config
  // image upload and documented reset/startup delays. Do not use BMI160 init.
  int8_t result = imu.beginI2C(sensorAddress, Wire);
  if (result != BMI2_OK) {
    Serial.printf("BMI270 beginI2C failed: %d\n", result);
    return false;
  }
  result = imu.disableAdvancedPowerSave();
  if (result != BMI2_OK) return false;
  bmi2_sens_config config[2] = {};
  config[0].type = BMI2_ACCEL;
  config[0].cfg.acc.odr = ACC_ODR;
  config[0].cfg.acc.range = ACC_RANGE_2G;
  config[0].cfg.acc.bwp = BMI2_ACC_NORMAL_AVG4;
  config[0].cfg.acc.filter_perf = BMI2_PERF_OPT_MODE;
  config[1].type = BMI2_GYRO;
  config[1].cfg.gyr.odr = GYR_ODR;
  config[1].cfg.gyr.range = GYR_RANGE_250_DPS;
  config[1].cfg.gyr.ois_range = BMI2_GYR_OIS_250;
  config[1].cfg.gyr.bwp = BMI2_GYR_NORMAL_MODE;
  config[1].cfg.gyr.filter_perf = BMI2_PERF_OPT_MODE;
  config[1].cfg.gyr.noise_perf = BMI2_PERF_OPT_MODE;
  result = imu.setConfigs(config, 2);
  if (result != BMI2_OK) {
    Serial.printf("BMI270 configuration failed: %d\n", result);
    return false;
  }
  delay(FILTER_SETTLE_MS); // Setup only. Sampling/calibration have no delays.
  // Check configuration using strict reads, independently of library callbacks.
  const uint8_t expectedAccConf = 0x80 | (BMI2_ACC_NORMAL_AVG4 << 4) | ACC_ODR;
  const uint8_t expectedGyrConf = 0xC0 | (BMI2_GYR_NORMAL_MODE << 4) | GYR_ODR;
  if (!checkRegister(REG_CHIP_ID, EXPECTED_CHIP_ID) ||
      !checkRegister(REG_ACC_CONF, expectedAccConf) ||
      !checkRegister(REG_ACC_RANGE, ACC_RANGE_2G) ||
      !checkRegister(REG_GYR_CONF, expectedGyrConf) ||
      !checkRegister(REG_GYR_RANGE, GYR_RANGE_250_DPS)) return false;
  uint8_t internal = 0, error = 0, power = 0, powerConf = 0;
  if (!readRegisters(sensorAddress, REG_INTERNAL_STATUS, &internal, 1) ||
      !readRegisters(sensorAddress, REG_ERROR, &error, 1) ||
      !readRegisters(sensorAddress, REG_POWER_CTRL, &power, 1) ||
      !readRegisters(sensorAddress, REG_POWER_CONF, &powerConf, 1)) return false;
  Serial.printf("INTERNAL_STATUS=0x%02X; ERR=0x%02X; PWR_CTRL=0x%02X\n",
                internal, error, power);
  // Init success is message 1; accel/gyro enable bits 2/1 must both be set.
  if ((internal & 0x0F) != 1 || error != 0 || (power & 0x06) != 0x06 ||
      (powerConf & 0x01) != 0) return false;
  uint8_t discard[12];
  return readRegisters(sensorAddress, REG_ACC_DATA, discard, sizeof(discard));
}
int16_t signedWord(const uint8_t *p) {
  uint16_t bits = uint16_t(p[0]) | (uint16_t(p[1]) << 8);
  return bits & 0x8000 ? int32_t(bits) - 65536 : bits;
}
void abortCalibration(const char *reason) {
  calibrating = false;
  message("Calibration aborted: %s Previous biases unchanged.\n", reason);
}
void updateCalibration() {
  if (!calibrating || uint32_t(millis() - calibrationAt) < CAL_PREP_MS) return;
  if (fabsf(magnitude - GRAVITY) > CAL_GRAVITY_TOLERANCE) {
    abortCalibration("acceleration inconsistent with rest."); return;
  }
  for (int i = 0; i < 3; ++i) {
    if (fabsf(gyroRaw[i]) > CAL_MAX_RATE_DPS) {
      abortCalibration("rotation detected; keep IMU stationary."); return;
    }
    sums[i] += gyroRaw[i];
    squares[i] += double(gyroRaw[i]) * gyroRaw[i];
  }
  if (++calibrationCount < CAL_SAMPLES) return;
  for (int i = 0; i < 3; ++i) {
    double mean = sums[i] / CAL_SAMPLES;
    double variance = fmax(0.0, squares[i] / CAL_SAMPLES - mean * mean);
    if (sqrt(variance) > CAL_MAX_STD_DPS) {
      abortCalibration("gyro varied too much; repeat while stationary."); return;
    }
  }
  for (int i = 0; i < 3; ++i) bias[i] = sums[i] / CAL_SAMPLES;
  calibrating = false;
  message("Calibration complete: %u fresh samples; biases dps=(%.4f, %.4f, %.4f).\n"
          "Biases now subtracted; stored in RAM only.\n", CAL_SAMPLES, bias[0], bias[1], bias[2]);
}
void sampleSensor() {
  uint8_t status = 0, bytes[12];
  fresh = false;
  if (!readRegisters(sensorAddress, REG_STATUS, &status, 1)) {
    ++readErrors;
    if (calibrating) abortCalibration("I2C status read failed.");
    return;
  }
  if ((status & BOTH_DATA_READY) != BOTH_DATA_READY) { ++notReadyCount; return; }
  if (!readRegisters(sensorAddress, REG_ACC_DATA, bytes, sizeof(bytes))) {
    ++readErrors;
    if (calibrating) abortCalibration("I2C data read failed.");
    return;
  }
  // BMI270 burst: acceleration XYZ first, then gyro XYZ, signed little-endian.
  for (int i = 0; i < 3; ++i) {
    gyroRaw[i] = signedWord(bytes + 6 + 2 * i) / GYR_LSB_PER_DPS;
    acceleration[i] = signedWord(bytes + 2 * i) * GRAVITY / ACC_LSB_PER_G;
  }
  float ax = acceleration[0], ay = acceleration[1], az = acceleration[2];
  magnitude = sqrtf(ax * ax + ay * ay + az * az);
  // Phase 2: X right, Y forward, Z up; forward lean is positive pitch.
  roll = atan2f(ax, az) * RAD_TO_DEGREES;
  pitch = atan2f(-ay, sqrtf(ax * ax + az * az)) * RAD_TO_DEGREES;
  fresh = true;
  ++goodSamples;
  updateCalibration();
}
void handleCommand() {
  if (!strcmp(commandLine, "help")) {
    message("Commands: help | status | calibrate | cancel\n"
            "calibrate: keep stationary; 2 s preparation, then average 300 fresh samples.\n"
            "Tilt assumes gravity only; no absolute yaw or balancing estimator.\n");
  } else if (!strcmp(commandLine, "status")) {
    message("BMI270 ready=%s address=0x%02X; motors disabled; fresh samples=%lu; "
            "read failures=%lu; not-ready polls=%lu\nBias dps=(%.4f,%.4f,%.4f); calibration=%s (%u/%u)\n",
            sensorReady ? "yes" : "no", sensorAddress, (unsigned long)goodSamples,
            (unsigned long)readErrors, (unsigned long)notReadyCount,
            bias[0], bias[1], bias[2], calibrating ? "active" : "inactive",
            calibrationCount, CAL_SAMPLES);
  } else if (!strcmp(commandLine, "calibrate")) {
    if (!sensorReady) { message("Cannot calibrate: BMI270 initialization failed. Reset after fixing wiring.\n"); return; }
    calibrating = true;
    calibrationAt = millis();
    calibrationCount = 0;
    for (int i = 0; i < 3; ++i) sums[i] = squares[i] = 0;
    message("KEEP IMU STATIONARY. Preparing for 2 seconds, then averaging 300 fresh samples (~3 s).\n"
            "Do not rotate: constant slow rotation can fool stationary checks.\n");
  } else if (!strcmp(commandLine, "cancel")) {
    calibrating = false;
    message("Calibration cancelled; existing biases unchanged.\n");
  } else message("Unknown command. Type help.\n");
}
void serviceCommands() {
  for (size_t n = 0; n < SERIAL_BUDGET && Serial.available(); ++n) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (commandOverflow) message("Command too long or invalid. Type help.\n");
      else if (commandLength) { commandLine[commandLength] = 0; handleCommand(); }
      commandLength = 0;
      commandOverflow = false;
    } else if (c >= 32 && c <= 126 && !commandOverflow) {
      if (commandLength + 1 < COMMAND_SIZE) commandLine[commandLength++] = c;
      else commandOverflow = true;
    } else commandOverflow = true;
  }
}
void holdJoints() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if(!ledcAttachChannel(18,50,16,0)||!ledcAttachChannel(19,50,16,1))return;
  ledcWrite(18,4915);ledcWrite(19,4915);
#else
  ledcSetup(0,50,16);ledcSetup(1,50,16);
  ledcWrite(0,4915);ledcWrite(1,4915);ledcAttachPin(18,0);ledcAttachPin(19,1);
#endif
}
void setup() {
  digitalWrite(LEFT_ENABLE_PIN, HIGH);
  digitalWrite(RIGHT_ENABLE_PIN, HIGH);
  pinMode(LEFT_ENABLE_PIN, OUTPUT);
  pinMode(RIGHT_ENABLE_PIN, OUTPUT);
  digitalWrite(25,LOW);pinMode(25,OUTPUT);digitalWrite(27,LOW);pinMode(27,OUTPUT);
  holdJoints(); // Shared ENABLE needs a 10k pull-up to 3.3V.
  Serial.begin(SERIAL_BAUD);
  delay(POWER_UP_MS);
  Serial.println("\nPhase 2 BMI270 test; shared ENABLE GPIO33 HIGH; wheel power OFF. Servos centered.");
  Serial.println("Accel tilt is for stationary/slow motion; no absolute yaw.");
  if (!Wire.begin(SDA_PIN, SCL_PIN)) {
    Serial.println("Wire.begin failed."); wiringHelp(); return;
  }
  Wire.setClock(I2C_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
  scanBus();
  if (!identify()) { wiringHelp(); return; }
  if (!initializeSensor()) {
    Serial.println("BMI270 initialization FAILED; no sensor values will be printed.");
    wiringHelp(); return;
  }
  sensorReady = true;
  Serial.println("BMI270 initialized: accel +/-2g; gyro +/-250 dps; both 100 Hz.");
  Serial.println("Output ~10 Hz: A=m/s^2, G=bias-corrected deg/s, |A|=m/s^2, R/P=degrees.");
  Serial.println("Keep stationary and enter calibrate. Other commands: help, status, cancel.");
  sampleAt = micros();
  printAt = millis();
}
void loop() {
  serviceCommands();
  if (sensorReady) {
    uint32_t now = micros();
    if (uint32_t(now - sampleAt) >= SAMPLE_US) {
      sampleAt = now; // Skip missed deadlines; never burst through queued samples.
      sampleSensor();
    }
    uint32_t nowMs = millis();
    if (calibrating && uint32_t(nowMs - calibrationAt) >= CAL_TIMEOUT_MS)
      abortCalibration("timed out waiting for fresh stationary samples.");
    if (uint32_t(nowMs - printAt) >= PRINT_MS) {
      printAt = nowMs;
      if (txSent == txLength) {
        if (fresh) {
          message("A=(%+.3f,%+.3f,%+.3f) G=(%+.3f,%+.3f,%+.3f) |A|=%.3f R=%+.2f P=%+.2f%s\n",
                  acceleration[0], acceleration[1], acceleration[2],
                  gyroRaw[0]-bias[0], gyroRaw[1]-bias[1], gyroRaw[2]-bias[2],
                  magnitude, roll, pitch, calibrating ? " CAL" : "");
        } else if (uint32_t(nowMs - warningAt) >= 1000) {
          warningAt = nowMs;
          message("No fresh paired accel/gyro sample; no readings reused. I2C failures=%lu. Check wiring/power.\n",
                  (unsigned long)readErrors);
        }
      }
      fresh = false;
    }
  }
  serviceTx();
}

