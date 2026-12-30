// robot_test.ino - Teensy 4.1: both legs, both wheels and the IMU running together. No balancing yet.
//
// CAN (all four leg motors):  22 -> CTX, 23 -> CRX
// Right wheel's MAX3485:      1 -> RXD, 0 -> TXD, 4 -> EN
// Left wheel's MAX3485:       8 -> RXD, 7 -> TXD, 5 -> EN
// IMU:                        18 SDA, 19 SCL, 2 INT, 3 RST
//
// Hold the body up so both legs hang freely and neither tyre touches anything.
//
// Serial Monitor commands (then Enter):
//   s       check everything, motors off
//   z       set zero, with both legs hanging straight down and still
//   v 15    speed in deg/s                          (max 60)
//   b 30    both legs crouch and stand back up      (max 90)
//   w 30    wheel speed for the demo, rpm           (max 100, minus = backward)
//   d 45    crouch, roll both wheels, stop, stand   (max 90)
//   a       live readings on/off
//   x       STOP. Any key + Enter during a move also stops it.
//
// The legs go limp and drop whenever a move ends or stops.

#include <FlexCAN_T4.h>
#include <Wire.h>
#include <SparkFun_BNO08x_Arduino_Library.h>

FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> can1;

const uint8_t HOST_ID = 0xFD;
enum : uint8_t { T_FEEDBACK = 2, T_ENABLE = 3, T_STOP = 4, T_READ = 17, T_WRITE = 18, T_FAULT = 21 };
enum : uint16_t { P_RUN_MODE = 0x7005, P_LIMIT_TORQUE = 0x700B, P_LOC_REF = 0x7016, P_LIMIT_SPD = 0x7017,
                  P_LIMIT_CUR = 0x7018, P_MECH_POS = 0x7019, P_VBUS = 0x701C, P_CAN_TIMEOUT = 0x7028 };

const float DEG = 57.29578f;
const float L1 = 100.0f, L2 = 90.0f;       // hip-knee and knee-wheel, mm
const uint32_t PERIOD_US = 5000;           // 200 control steps per second
const uint32_t SILENCE_MS = 100;           // no answer for this long -> stop
const float MAX_LAG = 15.0f, OVERSHOOT = 5.0f, MAX_TEMP = 60.0f;
const uint8_t MODE_RUN = 2, MODE_NONE = 9;

struct Joint {
  const char *name;
  uint8_t id;
  float sign, limit, torqueLimit, ampLimit;
  float pos, zero, torque, temp, peak;
  uint8_t mode, faults;
  bool heard;
  uint32_t lastMs;
};
Joint J[4] = {
  {"right hip",  1, -1.0f,  90.0f, 2.0f, 3.0f, 0, 0, 0, 0, 0, MODE_NONE, 0, false, 0},
  {"right knee", 3, +1.0f, 122.0f, 1.2f, 2.0f, 0, 0, 0, 0, 0, MODE_NONE, 0, false, 0},
  {"left hip",   2, -1.0f,  90.0f, 2.0f, 3.0f, 0, 0, 0, 0, 0, MODE_NONE, 0, false, 0},
  {"left knee",  4, +1.0f, 122.0f, 1.2f, 2.0f, 0, 0, 0, 0, 0, MODE_NONE, 0, false, 0},
};

bool zeroed = false, live = false;
float speedDps = 15.0f;
char why[120] = "";                        // reason for the last stop

// reply to the most recent parameter read
uint8_t gotId = 0; uint16_t gotIndex = 0; uint8_t gotRaw[4]; bool got = false;

// ------------------------------------------------------------ CAN
void sendFrame(uint8_t type, uint8_t id, const uint8_t *data) {
  CAN_message_t m;
  m.id = ((uint32_t)type << 24) | ((uint32_t)HOST_ID << 8) | id;
  m.flags.extended = 1;
  m.len = 8;
  if (data) memcpy(m.buf, data, 8); else memset(m.buf, 0, 8);
  can1.write(m);
}
void sendParam(uint8_t type, uint8_t id, uint16_t index, const void *value, uint8_t n) {
  uint8_t d[8] = {(uint8_t)(index & 0xFF), (uint8_t)(index >> 8), 0, 0, 0, 0, 0, 0};
  if (n) memcpy(d + 4, value, n);
  sendFrame(type, id, d);
}
void askFor(Joint &j, uint16_t index) { sendParam(T_READ, j.id, index, nullptr, 0); }
void writeFloat(Joint &j, uint16_t index, float v) { sendParam(T_WRITE, j.id, index, &v, 4); }

void handle(const CAN_message_t &m) {
  if (!m.flags.extended || m.len != 8) return;
  uint8_t type = (m.id >> 24) & 0x1F, hi = (m.id >> 16) & 0xFF, from = (m.id >> 8) & 0xFF;
  for (Joint &j : J) {
    if (j.id != from) continue;
    if (type == T_READ && hi == 0) {
      uint16_t index = m.buf[0] | (m.buf[1] << 8);
      if (index == P_MECH_POS) { memcpy(&j.pos, m.buf + 4, 4); j.heard = true; j.lastMs = millis(); }
      gotId = from; gotIndex = index; memcpy(gotRaw, m.buf + 4, 4); got = true;
    } else if (type == T_FEEDBACK) {
      j.mode = hi >> 6;
      j.faults = hi & 0x3F;
      j.torque = ((m.buf[4] << 8) | m.buf[5]) / 65535.0f * 12.0f - 6.0f;
      j.temp = ((m.buf[6] << 8) | m.buf[7]) / 10.0f;
    } else if (type == T_FAULT) {
      j.faults |= 0x40;
    }
  }
}
void pump() { CAN_message_t m; while (can1.readFIFO(m)) handle(m); }
void pumpFor(uint32_t ms) { uint32_t t = millis(); do pump(); while (millis() - t < ms); }

bool fresh(const Joint &j) { return j.heard && millis() - j.lastMs < SILENCE_MS; }
float angle(const Joint &j) { return j.sign * (j.pos - j.zero) * DEG; }
float rawFor(const Joint &j, float deg) { return j.zero + j.sign * deg / DEG; }

bool readRaw(Joint &j, uint16_t index, void *out) {
  got = false;
  askFor(j, index);
  uint32_t t = millis();
  while (millis() - t < 20) {
    pump();
    if (got && gotId == j.id && gotIndex == index) { memcpy(out, gotRaw, 4); return true; }
    got = false;
  }
  return false;
}
// Write a setting, then read it back to be sure it took.
bool setChecked(Joint &j, uint16_t index, const void *value, uint8_t n) {
  uint8_t back[4];
  for (int k = 0; k < 4; k++) {
    sendParam(T_WRITE, j.id, index, value, n);
    pumpFor(2);
    if (readRaw(j, index, back) && memcmp(back, value, n) == 0) return true;
  }
  snprintf(why, sizeof why, "%s: setting 0x%04X did not stick", j.name, index);
  return false;
}
bool setFloat(Joint &j, uint16_t index, float v) { return setChecked(j, index, &v, 4); }

// ------------------------------------------------------------ IMU
const int PIN_INT = 2, PIN_RST = 3;
BNO08x imu;
bool imuOk = false, imuLost = false;
float roll = 0, pitch = 0, gyro[3] = {0, 0, 0};    // degrees, degrees per second
uint32_t imuMs = 0, nAngle = 0, nGyro = 0, imuAge = 0;
uint32_t moveMs = 0;
uint32_t steps = 0, lateMax = 0, lateSteps = 0;    // control-step timing of the last move

bool startImu() {
  pinMode(PIN_INT, INPUT_PULLUP);
  pinMode(PIN_RST, OUTPUT);
  digitalWrite(PIN_RST, LOW); delay(20);
  digitalWrite(PIN_RST, HIGH);
  uint32_t t = millis();
  while (digitalRead(PIN_INT) == HIGH) if (millis() - t > 600) { Serial.println("IMU: INT never went low. Check INT 2, RST 3 and power."); return false; }
  delay(100);
  for (uint8_t address : {0x4B, 0x4A}) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() != 0) continue;
    if (imu.begin(address, Wire) && imu.enableGameRotationVector(5) && imu.enableGyro(5)) {
      imu.wasReset();
      imuMs = millis(); imuLost = false;
      return true;
    }
    sh2_close();                                   // free the library's only slot so a retry can work
  }
  Serial.println("IMU: did not start.");
  return false;
}

// Takes at most one waiting reading (about 1 ms). Never waits for the IMU.
void serviceImu() {
  if (!imuOk) return;
  if (digitalRead(PIN_INT) == LOW && imu.getSensorEvent()) {
    uint8_t id = imu.getSensorEventID();
    if (id == SENSOR_REPORTID_GAME_ROTATION_VECTOR) {
      float x = imu.getGameQuatI(), y = imu.getGameQuatJ(), z = imu.getGameQuatK(), w = imu.getGameQuatReal();
      roll = atan2f(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) * DEG;
      pitch = asinf(constrain(2 * (w * y - z * x), -1.0f, 1.0f)) * DEG;
      imuAge = max(imuAge, millis() - imuMs);
      imuMs = millis(); nAngle++;
    } else if (id == SENSOR_REPORTID_GYROSCOPE_CALIBRATED) {
      gyro[0] = imu.getGyroX() * DEG; gyro[1] = imu.getGyroY() * DEG; gyro[2] = imu.getGyroZ() * DEG;
      nGyro++;
    }
  }
  if (imu.wasReset() || millis() - imuMs > 200) { imuOk = false; imuLost = true; }   // restarted later, never mid-move
}

// ------------------------------------------------------------ wheels
const uint8_t SPEED_LOOP = 2;
const float AMPS_PER_COUNT = 8.0f / 32767.0f, WHEEL_RAMP = 60.0f;   // rpm per second
const int WHEEL_CUTOFF = 150;
struct Wheel {
  const char *name;
  HardwareSerialIMXRT &bus;
  int en;
  uint8_t id;
  float forward;                           // the wheels are mounted mirrored
  uint8_t sent[10], in[10]; int n; bool waiting;
  uint8_t mode, fault; int rpm; float amps; uint32_t lastMs, asked, answered;
};
Wheel W[2] = {
  {"right wheel", Serial1, 4, 1, -1.0f, {0}, {0}, 0, false, 0, 0, 0, 0, 0, 0, 0},
  {"left wheel",  Serial2, 5, 2, +1.0f, {0}, {0}, 0, false, 0, 0, 0, 0, 0, 0, 0},
};
bool wheelsOn = false;
float wheelWant = 0, wheelNow = 0, demoRpm = 30;           // rpm, forward positive

uint8_t crc8(const uint8_t *d, int n) {                    // CRC-8/MAXIM
  uint8_t c = 0;
  while (n--) { c ^= *d++; for (int i = 0; i < 8; i++) c = c & 1 ? (c >> 1) ^ 0x8C : c >> 1; }
  return c;
}

int16_t s16(const uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }


void wheelSend(Wheel &w, uint8_t *f, bool addCrc = true) { // hands 10 bytes to the serial port and returns at once
  if (addCrc) f[9] = crc8(f, 9);
  while (w.bus.available()) w.bus.read();
  memcpy(w.sent, f, 10);
  w.n = 0;
  w.bus.write(f, 10);
}
void wheelAsk(Wheel &w, float rpm) {
  int16_t v = lroundf(w.forward * rpm);
  uint8_t f[10] = {w.id, 0x64, (uint8_t)(v >> 8), (uint8_t)v, 0, 0, 0, 0, 0, 0};
  wheelSend(w, f);
  w.waiting = true; w.asked++;
}
void pollWheels() {
  for (Wheel &w : W) while (w.waiting && w.bus.available()) {
    if (w.n == 10) { memmove(w.in, w.in + 1, 9); w.n = 9; }
    w.in[w.n++] = w.bus.read();
    if (w.n < 10 || crc8(w.in, 9) != w.in[9] || memcmp(w.in, w.sent, 10) == 0 || w.in[0] != w.id) continue;
    w.waiting = false; w.answered++; w.lastMs = millis();
    w.mode = w.in[1]; w.amps = w.forward * s16(w.in + 2) * AMPS_PER_COUNT; w.rpm = lroundf(w.forward * s16(w.in + 4)); w.fault = w.in[8];
  }
}
bool wheelTry(Wheel &w, float rpm) {                       // ask and wait, only used outside a move
  wheelAsk(w, rpm);
  for (uint32_t t = millis(); millis() - t < 6;) { pump(); pollWheels(); if (!w.waiting) return true; }
  w.waiting = false;
  return false;
}
bool wheelSpeedMode(Wheel &w) {
  for (int k = 0; k < 6; k++) {
    uint8_t on[10] = {w.id, 0xA0, 0x08, 0, 0, 0, 0, 0, 0, 0};
    wheelSend(w, on); pumpFor(10);
    // Waveshare's page shows the mode code in the last byte; its enable example puts it in byte 2. Try both.
    uint8_t m[10] = {w.id, 0xA0, (uint8_t)(k & 1 ? SPEED_LOOP : 0), 0, 0, 0, 0, 0, 0, SPEED_LOOP};
    wheelSend(w, m, k & 1); pumpFor(10);
    if (wheelTry(w, 0) && w.mode == SPEED_LOOP) return true;
    pumpFor(5);
  }
  snprintf(why, sizeof why, "%s is not answering or would not take speed mode", w.name);
  return false;
}
void stopWheels() {
  wheelWant = wheelNow = 0;
  if (wheelsOn) for (int k = 0; k < 5; k++) for (Wheel &w : W) wheelTry(w, 0);
  wheelsOn = false;
}

void stopMotors() {
  uint32_t off = 0;
  for (int k = 0; k < 3; k++) { for (Joint &j : J) sendFrame(T_STOP, j.id, nullptr); pumpFor(3); }
  for (Joint &j : J) sendParam(T_WRITE, j.id, P_CAN_TIMEOUT, &off, 4);
  pumpFor(3);
  stopWheels();
}

// ------------------------------------------------------------ control step
bool safe(const float *cmd) {
  for (int i = 0; i < 4; i++) {
    Joint &j = J[i];
    float a = angle(j);
    if (!fresh(j)) snprintf(why, sizeof why, "%s stopped answering", j.name);
    else if (j.faults) snprintf(why, sizeof why, "%s reports fault 0x%02X", j.name, j.faults);
    else if (j.mode != MODE_RUN) snprintf(why, sizeof why, "%s switched itself off (mode %u)", j.name, j.mode);
    else if (j.temp > MAX_TEMP) snprintf(why, sizeof why, "%s is at %.0f C", j.name, j.temp);
    else if (!(fabsf(a) <= j.limit + OVERSHOOT)) snprintf(why, sizeof why, "%s is at %.1f deg, past its limit", j.name, a);
    else if (!(fabsf(cmd[i]) <= j.limit)) snprintf(why, sizeof why, "%s target %.1f deg is past its limit", j.name, cmd[i]);
    else if (fabsf(a - cmd[i]) > MAX_LAG) snprintf(why, sizeof why, "%s is %.0f deg off target: blocked or too little torque", j.name, fabsf(a - cmd[i]));
    else { if (fabsf(j.torque) > j.peak) j.peak = fabsf(j.torque); continue; }
    return false;
  }
  if (wheelsOn) for (Wheel &w : W) {
    if (millis() - w.lastMs > SILENCE_MS) snprintf(why, sizeof why, "%s stopped answering", w.name);
    else if (w.fault) snprintf(why, sizeof why, "%s reports fault 0x%02X", w.name, w.fault);
    else if (abs(w.rpm) > WHEEL_CUTOFF) snprintf(why, sizeof why, "%s reached %d rpm", w.name, w.rpm);
    else continue;
    return false;
  }
  if (Serial.available()) { snprintf(why, sizeof why, "stopped by you"); return false; }
  if (!Serial) { snprintf(why, sizeof why, "Serial Monitor was closed"); return false; }
  return true;
}

// Crouch by kneeDeg with each wheel under its hip and both knees bending backward. The legs mirror each other.
void crouch(float kneeDeg, float *cmd) {
  float r = kneeDeg / DEG, h = atan2f(L2 * sinf(r), L1 + L2 * cosf(r)) * DEG;
  cmd[0] = -h; cmd[1] = kneeDeg;           // right
  cmd[2] = h;  cmd[3] = -kneeDeg;          // left
}

void showLine() {
  Serial.printf("  R hip %+6.1f knee %+6.1f   L hip %+6.1f knee %+6.1f", angle(J[0]), angle(J[1]), angle(J[2]), angle(J[3]));
  if (wheelsOn) Serial.printf("   wheels R %+4d L %+4d rpm", W[0].rpm, W[1].rpm);
  if (imuOk) Serial.printf("   roll %+5.1f pitch %+5.1f", roll, pitch); else Serial.print("   no IMU");
  Serial.println();
}

uint32_t nextStep = 0;
bool step(const float *cmd) {              // one 5 ms control step
  if (!safe(cmd)) return false;
  if (wheelsOn) {
    float d = WHEEL_RAMP * PERIOD_US * 1e-6f;
    wheelNow += constrain(wheelWant - wheelNow, -d, d);
    for (Wheel &w : W) wheelAsk(w, wheelNow);
  }
  for (int i = 0; i < 4; i++) { writeFloat(J[i], P_LOC_REF, rawFor(J[i], cmd[i])); askFor(J[i], P_MECH_POS); }
  static uint32_t shown = 0;
  if (millis() - shown >= 250) { shown = millis(); showLine(); }
  nextStep += PERIOD_US;
  while ((int32_t)(nextStep - micros()) > 2000) { pump(); pollWheels(); serviceImu(); }   // only read the IMU when there is time to spare
  while ((int32_t)(micros() - nextStep) < 0) { pump(); pollWheels(); }
  uint32_t late = micros() - nextStep;
  steps++; lateMax = max(lateMax, late); if (late > 500) lateSteps++;
  if (late > PERIOD_US) nextStep = micros();
  return true;
}

bool glide(float x0, float x1, float holdS) {              // smooth crouch from x0 to x1, then hold
  float d = max(0.3f, fabsf(x1 - x0) * 1.5708f / speedDps), cmd[4];
  for (uint32_t t0 = micros();;) {
    float s = (micros() - t0) * 1e-6f, u = min(s / d, 1.0f);
    crouch(x0 + (x1 - x0) * (1 - cosf(PI * u)) / 2, cmd);
    if (!step(cmd)) return false;
    if (s >= d + holdS) return true;
  }
}
bool roll2(float x, float rpm, float seconds) {            // hold the crouch while the wheels turn
  float cmd[4]; crouch(x, cmd);
  wheelWant = rpm;
  for (uint32_t t0 = millis(); millis() - t0 < seconds * 1000;) if (!step(cmd)) return false;
  return true;
}

bool switchOn(int which) {
  float hold[4];
  for (int i = 0; i <= which; i++) hold[i] = J[i].pos;
  Joint &j = J[which];
  for (int tries = 1; tries <= 5; tries++) {
    j.mode = MODE_NONE;
    sendFrame(T_ENABLE, j.id, nullptr);
    for (int k = 0; k < 4; k++) {
      pumpFor(5);
      for (int i = 0; i <= which; i++) { writeFloat(J[i], P_LOC_REF, hold[i]); askFor(J[i], P_MECH_POS); }
    }
    pumpFor(5);
    if (j.mode == MODE_RUN) { Serial.printf("  %s on (%d %s)\n", j.name, tries, tries == 1 ? "try" : "tries"); return true; }
  }
  snprintf(why, sizeof why, "%s would not switch on (mode %u, faults 0x%02X)", j.name, j.mode, j.faults);
  return false;
}

bool runMove(float range, bool wheels) {
  if (wheels) { for (Wheel &w : W) if (!wheelSpeedMode(w)) return false; }
  uint8_t csp = 5; uint32_t timeout = 10000;                 // position mode; motor resets after 0.5 s of silence
  for (Joint &j : J) {
    j.peak = 0; j.faults = 0;
    sendFrame(T_STOP, j.id, nullptr); pumpFor(5);
    if (!setChecked(j, P_RUN_MODE, &csp, 1) || !setFloat(j, P_LIMIT_TORQUE, j.torqueLimit) ||
        !setFloat(j, P_LIMIT_CUR, j.ampLimit) || !setFloat(j, P_LIMIT_SPD, 0.3f) ||
        !setChecked(j, P_CAN_TIMEOUT, &timeout, 4)) return false;
  }
  for (int k = 0; k < 5; k++) { for (Joint &j : J) askFor(j, P_MECH_POS); pumpFor(5); }
  for (Joint &j : J) {
    if (!fresh(j)) { snprintf(why, sizeof why, "%s is not answering", j.name); return false; }
    if (fabsf(angle(j)) > 5) { snprintf(why, sizeof why, "%s is at %.1f deg; let both legs hang straight first", j.name, angle(j)); return false; }
    if (!setFloat(j, P_LOC_REF, j.pos)) return false;        // target = where it already is
  }
  for (int i = 0; i < 4; i++) if (!switchOn(i)) return false;
  if (wheels) {
    for (Wheel &w : W) if (!wheelTry(w, 0) && !wheelTry(w, 0)) { snprintf(why, sizeof why, "%s is not answering", w.name); return false; }
    wheelsOn = true; wheelNow = wheelWant = 0;
  }

  float a0[4], cmd[4];
  for (int i = 0; i < 4; i++) a0[i] = angle(J[i]);
  for (Wheel &w : W) w.asked = w.answered = 0;
  steps = lateMax = lateSteps = nAngle = nGyro = imuAge = 0; imuMs = moveMs = millis();
  nextStep = micros();
  for (int n = 0; n <= 100; n++) {                           // ease from the hanging angles to exact zero
    for (int i = 0; i < 4; i++) cmd[i] = a0[i] * (1 - n / 100.0f);
    if (!step(cmd)) return false;
  }
  for (Joint &j : J) writeFloat(j, P_LIMIT_SPD, speedDps / DEG * 1.5f + 0.2f);
  if (!glide(0, range, 0.5f)) return false;
  if (wheels) {
    float ramp = fabsf(demoRpm) / WHEEL_RAMP;
    if (!roll2(range, demoRpm, 3.0f + ramp) || !roll2(range, 0, 0.7f + ramp)) return false;
  }
  return glide(range, 0, 0.5f);
}

// ------------------------------------------------------------ commands
void showStatus() {
  uint32_t ecr = FLEXCANb_ECR(CAN1), conf = (FLEXCANb_ESR1(CAN1) >> 4) & 3;
  Serial.printf("CAN %s, send errors %lu, receive errors %lu\n", conf == 0 ? "healthy" : conf == 1 ? "ERROR PASSIVE" : "BUS OFF",
                (unsigned long)(ecr & 0xFF), (unsigned long)((ecr >> 8) & 0xFF));
  for (Joint &j : J) {
    float v;
    if (!readRaw(j, P_VBUS, &v)) Serial.printf("  %-11s (ID %u): NOT ANSWERING\n", j.name, j.id);
    else Serial.printf("  %-11s (ID %u): %.1f V, %+.1f deg%s\n", j.name, j.id, v, angle(j), zeroed ? "" : " (zero not set)");
  }
  for (Wheel &w : W) {
    if (!wheelTry(w, 0) && !wheelTry(w, 0) && !wheelTry(w, 0)) Serial.printf("  %-11s (ID %u): NOT ANSWERING\n", w.name, w.id);
    else Serial.printf("  %-11s (ID %u): %d rpm, fault 0x%02X\n", w.name, w.id, w.rpm, w.fault);
  }
  if (imuOk) Serial.printf("  IMU: roll %+.1f, pitch %+.1f deg\n", roll, pitch); else Serial.println("  IMU: NOT ANSWERING");
}

void setZero() {
  float first[4];
  for (int pass = 0; pass < 2; pass++) {
    for (int k = 0; k < 60; k++) { for (Joint &j : J) askFor(j, P_MECH_POS); pumpFor(5); }
    for (int i = 0; i < 4; i++) {
      if (!fresh(J[i])) { Serial.printf("Zero NOT set: %s is not answering.\n", J[i].name); return; }
      if (pass && fabsf(J[i].pos - first[i]) * DEG > 1) { Serial.println("Zero NOT set: hold the legs still and try again."); return; }
      first[i] = J[i].pos;
    }
  }
  for (Joint &j : J) j.zero = j.pos;
  zeroed = true;
  Serial.println("Zero set for all four joints.");
}

const char *HELP = "Commands: s  z  v 15  b 30  w 30  d 45  a  x";
void command(char c, float x, bool hasX) {
  if (c == 'z') setZero();
  else if (c == 's') showStatus();
  else if (c == 'a') live = !live;
  else if (c == 'x') { stopMotors(); for (Wheel &w : W) wheelTry(w, 0); Serial.println("Motors off."); }
  else if (c == 'v') {
    if (hasX && x > 0 && x <= 60) speedDps = x;
    Serial.printf("Speed %.0f deg/s (max 60)\n", speedDps);
  } else if (c == 'w') {
    if (hasX && fabsf(x) <= 100) demoRpm = x;
    Serial.printf("Demo wheel speed %.0f rpm (max 100)\n", demoRpm);
  } else if (c == 'b' || c == 'd') {
    if (!hasX || !(x > 0 && x <= 90)) { Serial.printf("Give a crouch from 1 to 90, for example: %c 30\n", c); return; }
    if (!zeroed) { Serial.println("Set zero first: let both legs hang still, then type z"); return; }
    Serial.printf("Moving %s, crouch %.0f deg at %.0f deg/s. Any key + Enter stops.\n", c == 'd' ? "legs and wheels" : "both legs", x, speedDps);
    why[0] = 0;
    bool ok = runMove(x, c == 'd');
    float ranS = max(0.001f, (millis() - moveMs) / 1000.0f);
    uint32_t asked[2] = {W[0].asked, W[1].asked}, answered[2] = {W[0].answered, W[1].answered};
    stopMotors();
    if (ok) Serial.println("Done. Motors off."); else Serial.printf("STOPPED: %s. Motors off.\n", why);
    Serial.printf("Peak torque: R hip %.2f, R knee %.2f, L hip %.2f, L knee %.2f Nm\n", J[0].peak, J[1].peak, J[2].peak, J[3].peak);
    if (ok) {
      Serial.printf("Timing: %lu steps, worst %lu us late, %lu more than 0.5 ms late\n", (unsigned long)steps, (unsigned long)lateMax, (unsigned long)lateSteps);
      if (c == 'd') Serial.printf("Wheels answered: right %lu of %lu, left %lu of %lu\n", (unsigned long)answered[0], (unsigned long)asked[0], (unsigned long)answered[1], (unsigned long)asked[1]);
      Serial.printf("IMU: %.0f angle and %.0f rate readings per second, longest gap %lu ms%s\n", nAngle / ranS, nGyro / ranS, (unsigned long)imuAge, imuOk ? "" : "  LOST CONTACT");
    }
    while (Serial.available()) Serial.read();
  } else Serial.println(HELP);
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 4000) {}
  pinMode(LED_BUILTIN, OUTPUT);
  for (Wheel &w : W) { w.bus.begin(115200); w.bus.transmitterEnable(w.en); }
  can1.begin();
  can1.setBaudRate(1000000);
  can1.enableFIFO();
  can1.setFIFOFilter(ACCEPT_ALL);
  stopMotors();
  Wire.begin();
  Wire.setClock(400000);
  Serial.println("\nrobot_test, motors off.");
  imuOk = startImu();
  for (int k = 0; k < 5; k++) { for (Joint &j : J) askFor(j, P_MECH_POS); pumpFor(5); }
  for (int k = 0; k < 20; k++) { serviceImu(); delay(2); }
  showStatus();
  Serial.println(HELP);
}

void loop() {
  static uint32_t asked = 0, shown = 0, retry = 0;
  static char line[24]; static uint8_t n = 0;
  pump();
  serviceImu();
  if (!imuOk && millis() - retry > 5000) {
    if (imuLost) { Serial.println("Lost the IMU. Restarting it."); sh2_close(); imuLost = false; }
    imuOk = startImu();
    if (imuOk) Serial.println("IMU ok.");
    retry = millis(); asked = millis();
    for (Joint &j : J) if (j.heard) askFor(j, P_MECH_POS);
    pumpFor(10);
  }
  if (millis() - asked >= 10) {
    asked = millis();
    bool all = true;
    for (Joint &j : J) { askFor(j, P_MECH_POS); all = all && fresh(j); }
    // A motor that loses power can come back with a different angle, so the old zero is no longer safe.
    if (zeroed && !all) { zeroed = false; Serial.println("Lost contact with a motor. Zero cleared: set it again with z"); }
    digitalWrite(LED_BUILTIN, all ? (millis() / 500) & 1 : LOW);
  }
  if (live && millis() - shown >= 250) { shown = millis(); showLine(); }
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') { if (n < sizeof line - 1) line[n++] = c; continue; }
    if (!n) continue;
    line[n] = 0; n = 0;
    delay(5);
    while (Serial.available() && (Serial.peek() == '\n' || Serial.peek() == '\r')) Serial.read();
    char *end; float x = strtof(line + 1, &end);
    command(tolower(line[0]), x, end != line + 1);
    pumpFor(5);
    for (Joint &j : J) askFor(j, P_MECH_POS);
    pumpFor(5);
  }
}
