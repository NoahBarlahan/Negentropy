/* Standalone classic ESP32 + two A4988 motor wiring test. No libraries needed.
   Positive RPM means robot-forward, after verifying the inversion constants.
   Left ENABLE=GPIO19; right ENABLE=GPIO33. Do not tie these lines together.
   Both drivers are enabled/disabled together by software.
   Actual RPM below means the software ramp, NOT measured wheel speed. */
#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <ctype.h>

constexpr uint8_t LEFT_STEP = 25;
constexpr uint8_t LEFT_DIR = 26;
constexpr uint8_t RIGHT_STEP = 27;
constexpr uint8_t RIGHT_DIR = 32;
constexpr uint8_t LEFT_ENABLE = 19;
constexpr uint8_t RIGHT_ENABLE = 33;
constexpr uint32_t SERIAL_BAUD = 115200;
constexpr int FULL_STEPS_PER_REV = 200; // Check motor step angle; NEMA 17 is frame size.
constexpr int MICROSTEPS = 8;           // Hardware MS1=HIGH, MS2=HIGH, MS3=LOW.
constexpr bool LEFT_DIR_INVERT = false;
constexpr bool RIGHT_DIR_INVERT = true; // Starting assumption for mirrored mounting.
constexpr float INITIAL_TEST_RPM = 10.0f;
constexpr float MAX_RPM = 30.0f;
constexpr float ACCEL_RPM_PER_SECOND = 5.0f;
constexpr uint32_t STEP_HIGH_US = 3;
constexpr uint32_t STEP_LOW_US = 3;
constexpr uint32_t DIR_SETUP_US = 3;
constexpr uint32_t DIR_HOLD_US = 3;
constexpr uint32_t ENABLE_SETTLE_US = 2000;
constexpr uint32_t RAMP_UPDATE_US = 1000;
constexpr uint32_t MAX_RAMP_DT_US = 10000; // Never catch up with a sudden speed jump.
constexpr size_t LINE_CAPACITY = 80;
constexpr size_t REPLY_CAPACITY = 1600;
constexpr size_t SERIAL_BYTES_PER_LOOP = 32;
static_assert(FULL_STEPS_PER_REV > 0 && MICROSTEPS > 0, "Invalid step count");
static_assert(STEP_HIGH_US >= 3 && STEP_LOW_US >= 3 &&
              DIR_SETUP_US >= 3 && DIR_HOLD_US >= 3, "Timing too short");

struct Motor {
  uint8_t stepPin, dirPin;
  bool invert;
  float target = 0, actual = 0;
  bool high = false, dirForward = true;
  uint32_t riseAt = 0, fallAt = 0, dirAt = 0;
  Motor(uint8_t s, uint8_t d, bool i) : stepPin(s), dirPin(d), invert(i) {}
};
Motor leftMotor(LEFT_STEP, LEFT_DIR, LEFT_DIR_INVERT);
Motor rightMotor(RIGHT_STEP, RIGHT_DIR, RIGHT_DIR_INVERT);
bool enabled = false;
bool disableWhenStopped = false;
uint32_t enabledAt = 0, rampAt = 0;
char line[LINE_CAPACITY];
size_t lineLength = 0;
bool badLine = false;
char reply[REPLY_CAPACITY];
size_t replyLength = 0, replySent = 0;

// Replies use a bounded buffer and nonblocking UART writes. A new reply replaces
// any unsent older reply; motor commands are never stored as a motion sequence.
void say(const char *format, ...) {
  va_list args;
  va_start(args, format);
  vsnprintf(reply, sizeof(reply), format, args);
  va_end(args);
  replyLength = strlen(reply);
  replySent = 0;
}
void serviceReply() {
  int room = Serial.availableForWrite();
  size_t n = replyLength - replySent;
  if (n > SERIAL_BYTES_PER_LOOP) n = SERIAL_BYTES_PER_LOOP;
  if (room <= 0) return;
  if (n > (size_t)room) n = (size_t)room;
  if (n) replySent += Serial.write((const uint8_t *)reply + replySent, n);
}
void help() {
  say("Commands (complete lines, signed wheel RPM, range -%.0f to +%.0f):\n"
      "help | status\nleft <signedRPM> | right <signedRPM>\n"
      "both <signedRPM> | spin <signedRPM>\n"
      "stop    Ramp both to zero, then disable.\n"
      "disable Immediately disable; fresh motion command required.\n"
      "Positive = robot-forward; spin positive = left forward/right reverse.\n"
      "Start with both %.0f. No automatic motion.\n", MAX_RPM, MAX_RPM,
      INITIAL_TEST_RPM);
}
void initMotor(Motor &m) {
  digitalWrite(m.stepPin, LOW);
  pinMode(m.stepPin, OUTPUT);
  digitalWrite(m.dirPin, m.dirForward != m.invert ? HIGH : LOW);
  pinMode(m.dirPin, OUTPUT);
  m.fallAt = m.dirAt = micros();
}
void immediateDisable() {
  digitalWrite(LEFT_ENABLE, HIGH);
  digitalWrite(RIGHT_ENABLE, HIGH); // Remove drive immediately, even during a STEP HIGH.
  enabled = false;
  disableWhenStopped = false;
  leftMotor.target = leftMotor.actual = 0;
  rightMotor.target = rightMotor.actual = 0;
  // serviceMotor completes any existing HIGH with its minimum width intact.
  // No new rising edges are generated while disabled.
}
void motion(float l, float r) {
  if (!enabled && (l != 0 || r != 0)) {
    digitalWrite(LEFT_ENABLE, LOW);
    digitalWrite(RIGHT_ENABLE, LOW);
    enabledAt = micros();
    rampAt = enabledAt;
    enabled = true;
  }
  leftMotor.target = l;
  rightMotor.target = r;
  disableWhenStopped = (l == 0 && r == 0);
}
float approach(float value, float goal, float amount) {
  if (value < goal) return fminf(value + amount, goal);
  return fmaxf(value - amount, goal);
}
void rampMotor(Motor &m, float amount) {
  // Opposite-sign requests first decelerate to exactly zero. Acceleration in
  // the new direction starts on a subsequent ramp update, never across zero.
  float goal = m.target;
  if ((m.actual > 0 && goal < 0) || (m.actual < 0 && goal > 0)) goal = 0;
  m.actual = approach(m.actual, goal, amount);
}
void serviceRamp() {
  uint32_t now = micros();
  uint32_t elapsed = now - rampAt; // Unsigned subtraction handles micros wrap.
  if (elapsed < RAMP_UPDATE_US) return;
  rampAt = now;
  if (!enabled || uint32_t(now - enabledAt) < ENABLE_SETTLE_US) return;
  if (elapsed > MAX_RAMP_DT_US) elapsed = MAX_RAMP_DT_US;
  float amount = ACCEL_RPM_PER_SECOND * (elapsed / 1000000.0f);
  rampMotor(leftMotor, amount);
  rampMotor(rightMotor, amount);
  if (disableWhenStopped && leftMotor.actual == 0 && rightMotor.actual == 0 &&
      !leftMotor.high && !rightMotor.high) immediateDisable();
}
void serviceMotor(Motor &m) {
  uint32_t now = micros();
  if (m.high) {
    if (uint32_t(now - m.riseAt) >= STEP_HIGH_US) {
      digitalWrite(m.stepPin, LOW);
      m.fallAt = micros(); // Timestamp AFTER the physical write, conservatively.
      m.high = false;
    }
    return;
  }
  if (!enabled || m.actual == 0 ||
      uint32_t(now - enabledAt) < ENABLE_SETTLE_US) return;
  bool forward = m.actual > 0;
  if (forward != m.dirForward) {
    // STEP must be LOW; also preserve hold time after the preceding rising edge.
    if (uint32_t(now - m.riseAt) < DIR_HOLD_US ||
        uint32_t(now - m.fallAt) < STEP_LOW_US) return;
    digitalWrite(m.dirPin, forward != m.invert ? HIGH : LOW);
    m.dirAt = micros();
    m.dirForward = forward;
    return;
  }
  if (uint32_t(now - m.dirAt) < DIR_SETUP_US ||
      uint32_t(now - m.fallAt) < STEP_LOW_US) return;
  float hz = fabsf(m.actual) * FULL_STEPS_PER_REV * MICROSTEPS / 60.0f;
  double period = 1000000.0 / hz;
  // Extremely tiny valid speeds cannot be timed with a 32-bit microsecond clock.
  // Remain stationary until the ramp/request reaches a representable frequency.
  if (period > 2147483647.0) return;
  uint32_t interval = (uint32_t)ceil(period);
  if (uint32_t(now - m.riseAt) < interval) return;
  digitalWrite(m.stepPin, HIGH);
  m.riseAt = micros();
  m.high = true; // No catch-up bursts if the CPU is delayed.
}
void status() {
  say("Enabled: %s; disable after ramp: %s\n"
      "Left  target=%+.3f actual=%+.3f RPM; invert=%s\n"
      "Right target=%+.3f actual=%+.3f RPM; invert=%s\n"
      "ENABLE GPIOs: left=%u right=%u (active LOW).\n"
      "Actual = software ramp, not encoder feedback.\n"
      "Full steps/rev=%d; microsteps=%d; max=%.1f RPM; accel=%.1f RPM/s\n",
      enabled ? "yes" : "no", disableWhenStopped ? "yes" : "no",
      leftMotor.target, leftMotor.actual, LEFT_DIR_INVERT ? "true" : "false",
      rightMotor.target, rightMotor.actual, RIGHT_DIR_INVERT ? "true" : "false",
      LEFT_ENABLE, RIGHT_ENABLE,
      FULL_STEPS_PER_REV, MICROSTEPS, MAX_RPM, ACCEL_RPM_PER_SECOND);
}
void command(char *text) {
  char *save = nullptr;
  char *cmd = strtok_r(text, " \t", &save);
  if (!cmd) return;
  char *arg = strtok_r(nullptr, " \t", &save);
  char *extra = strtok_r(nullptr, " \t", &save);
  bool isMotion = !strcmp(cmd, "left") || !strcmp(cmd, "right") ||
                  !strcmp(cmd, "both") || !strcmp(cmd, "spin");
  if (isMotion) {
    char *end = nullptr;
    // Require a decimal number; reject hex, NaN, infinity and trailing junk.
    bool decimal = arg != nullptr;
    if (arg) for (char *p = arg; *p; ++p)
      if (!isdigit((unsigned char)*p) && !strchr("+-.eE", *p)) decimal = false;
    float rpm = arg ? strtof(arg, &end) : 0;
    if (!decimal || extra || end == arg || !end || *end ||
        !isfinite(rpm) || fabsf(rpm) > MAX_RPM) {
      say("Rejected: use %s <finite decimal RPM>, range -%.0f to +%.0f.\n",
          cmd, MAX_RPM, MAX_RPM);
      return;
    }
    if (!strcmp(cmd, "left")) motion(rpm, 0);
    else if (!strcmp(cmd, "right")) motion(0, rpm);
    else if (!strcmp(cmd, "both")) motion(rpm, rpm);
    else motion(rpm, -rpm);
    say("Accepted %s %+.3f RPM.\n", cmd, rpm);
  } else if (arg) say("Rejected: unexpected argument. Type help.\n");
  else if (!strcmp(cmd, "help")) help();
  else if (!strcmp(cmd, "status")) status();
  else if (!strcmp(cmd, "stop")) {
    motion(0, 0);
    say("Stopping: ramp to zero, then disable.\n");
  } else if (!strcmp(cmd, "disable")) {
    immediateDisable();
    say("Disabled. Targets cleared; fresh motion command required.\n");
  } else say("Rejected: unknown command. Type help.\n");
}
void serviceInput() {
  for (size_t n = 0; n < SERIAL_BYTES_PER_LOOP && Serial.available(); ++n) {
    char c = (char)Serial.read();
    if (c == '\r' || c == '\n') {
      if (badLine) say("Rejected: line too long or invalid character.\n");
      else if (lineLength) { line[lineLength] = '\0'; command(line); }
      lineLength = 0;
      badLine = false;
    } else if ((c >= 32 && c <= 126) || c == '\t') {
      if (lineLength + 1 < LINE_CAPACITY && !badLine) line[lineLength++] = c;
      else badLine = true;
    } else badLine = true;
    serviceMotor(leftMotor);
    serviceMotor(rightMotor);
  }
}
void setup() {
  // Each separate ENABLE line needs its own 10k pull-up to 3.3 V.
  digitalWrite(LEFT_ENABLE, HIGH);
  digitalWrite(RIGHT_ENABLE, HIGH);
  pinMode(LEFT_ENABLE, OUTPUT);
  pinMode(RIGHT_ENABLE, OUTPUT);
  initMotor(leftMotor);
  initMotor(rightMotor);
  Serial.begin(SERIAL_BAUD);
  rampAt = micros();
  say("MOTOR WIRING TEST - no automatic motion\n"
      "Lift wheels clear of the table.\n"
      "Set hardware current limits before testing.\n"
      "Never connect/disconnect motors with driver power on.\n"
      "Disabled motors can still coast or be moved mechanically.\n"
      "Type help. Initial test: both %.0f (maximum %.0f RPM).\n",
      INITIAL_TEST_RPM, MAX_RPM);
}
void loop() {
  serviceMotor(leftMotor);
  serviceMotor(rightMotor);
  serviceRamp();
  serviceInput();
  serviceReply();
}

