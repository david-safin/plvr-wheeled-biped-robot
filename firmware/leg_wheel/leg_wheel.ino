// leg_wheel.ino - Teensy 4.1: one leg and its wheel running together, with one stop for both.
// Wiring: the leg as in leg_move, plus the wheel's RS485 board as in wheel_test.
//
// Serial Monitor commands (type, then Enter):
//   z       set zero, with the leg hanging straight down and still
//   d 45    demo: crouch to 45, roll the wheel forward 3 s, stop it, stand back up   (max 90)
//   w 30    wheel speed for the demo, rpm          (default 30, max 100, minus = backward)
//   k 10    knee   0 -> +10 -> -10 -> 0 degrees   (max 120)
//   h 10    hip    same                           (max 90)
//   b 30    both   crouch and stand, knee bends backward, wheel under the hip (knee max 120)
//   v 15    peak speed, degrees per second        (default 15, max 60)
//   a       live angles on/off        s   link status
//   x       STOP. While moving, any key + Enter stops. The leg goes limp and drops.
//
// Counterclockwise, seen from the leg side of the stand, is positive.
// Motors are only on during a move. Keep the tyre off the ground.

// ---- Which leg is connected? true = right leg (IDs 1 and 3), false = left leg (IDs 2 and 4) ----
const bool RIGHT_LEG = false;

#include <FlexCAN_T4.h>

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
Joint J[2] = {
  {"hip",  RIGHT_LEG ? 1 : 2, -1.0f,  90.0f, 2.0f, 3.0f, 0, 0, 0, 0, 0, MODE_NONE, 0, false, 0},
  {"knee", RIGHT_LEG ? 3 : 4, +1.0f, 122.0f, 1.2f, 2.0f, 0, 0, 0, 0, 0, MODE_NONE, 0, false, 0},
};
Joint &hip = J[0], &knee = J[1];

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

// ------------------------------------------------------------ wheel
#define BUS Serial1
const int PIN_DE = 4;
const uint8_t WHEEL_ID = RIGHT_LEG ? 1 : 2, SPEED_LOOP = 2;
const float FORWARD = RIGHT_LEG ? -1 : 1;  // the wheels are mounted mirrored
const float AMPS_PER_COUNT = 8.0f / 32767.0f, WHEEL_RAMP = 60.0f;   // rpm per second
const int SPEED_CUTOFF = 150;
struct { uint8_t mode, fault; float amps; int rpm; float deg; uint32_t ms; } fb;
bool wheelOn = false;
float wheelWant = 0, wheelNow = 0, demoRpm = 30;           // rpm, forward positive

uint8_t crc8(const uint8_t *d, int n) {                    // CRC-8/MAXIM
  uint8_t c = 0;
  while (n--) { c ^= *d++; for (int i = 0; i < 8; i++) c = c & 1 ? (c >> 1) ^ 0x8C : c >> 1; }
  return c;
}

bool exchange(uint8_t *f, uint8_t *reply, uint32_t waitUs, bool addCrc = true) {   // send 10 bytes, wait for 10 back
  if (addCrc) f[9] = crc8(f, 9);
  while (BUS.available()) BUS.read();
  BUS.write(f, 10);
  BUS.flush();
  if (!reply) return true;
  int n = 0;
  uint32_t t = micros();
  while (micros() - t < waitUs) {
    pump();                                                // keep listening to the leg
    if (!BUS.available()) continue;
    if (n == 10) { memmove(reply, reply + 1, 9); n = 9; }  // slide along until a frame checks out
    reply[n++] = BUS.read();
    if (n == 10 && crc8(reply, 9) == reply[9] && memcmp(reply, f, 10) != 0) { return true; }   // skip our own echo
  }
  return false;
}
int16_t s16(const uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }

bool drive(int16_t value) {                                // rpm in speed loop, counts in current loop
  uint8_t f[10] = {WHEEL_ID, 0x64, (uint8_t)(value >> 8), (uint8_t)value, 0, 0, 0, 0, 0, 0}, r[10];
  if (!exchange(f, r, 4000) || r[0] != WHEEL_ID) return false;
  fb.mode = r[1]; fb.amps = s16(r + 2) * AMPS_PER_COUNT; fb.rpm = s16(r + 4);
  fb.deg = (uint16_t)s16(r + 6) * 360.0f / 32767.0f; fb.fault = r[8]; fb.ms = millis();
  return true;
}
bool setMode(uint8_t mode) {                               // confirmed by the mode byte in the next reply
  for (int k = 0; k < 6; k++) {
    uint8_t on[10] = {WHEEL_ID, 0xA0, 0x08, 0, 0, 0, 0, 0, 0, 0};
    exchange(on, nullptr, 0); delay(10);
    // Waveshare's page shows the mode code in the last byte; its enable example puts it in byte 2. Try both.
    uint8_t m[10] = {WHEEL_ID, 0xA0, (uint8_t)(k & 1 ? mode : 0), 0, 0, 0, 0, 0, 0, mode};
    exchange(m, nullptr, 0, k & 1); delay(10);
    if (drive(0) && fb.mode == mode) return true;
    delay(5);
  }
  snprintf(why, sizeof why, "wheel did not accept mode %u (reports %u)", mode, fb.mode);
  return false;
}
void wheelStep() {                           // once per control step while the wheel is in use
  float d = WHEEL_RAMP * PERIOD_US * 1e-6f;
  wheelNow += constrain(wheelWant - wheelNow, -d, d);
  drive(lroundf(FORWARD * wheelNow));
}
void stopWheel() {
  wheelWant = wheelNow = 0;
  if (wheelOn) for (int k = 0; k < 5; k++) { drive(0); pumpFor(3); }
  wheelOn = false;
}

void stopMotors() {
  uint32_t off = 0;
  for (int k = 0; k < 3; k++) { for (Joint &j : J) sendFrame(T_STOP, j.id, nullptr); pumpFor(3); }
  for (Joint &j : J) sendParam(T_WRITE, j.id, P_CAN_TIMEOUT, &off, 4);
  pumpFor(3);
  stopWheel();
}

// ------------------------------------------------------------ control step
bool safe(float hipCmd, float kneeCmd, bool needRun) {
  float cmd[2] = {hipCmd, kneeCmd};
  for (int i = 0; i < 2; i++) {
    Joint &j = J[i];
    float a = angle(j);
    if (!fresh(j)) snprintf(why, sizeof why, "%s stopped answering", j.name);
    else if (j.faults) snprintf(why, sizeof why, "%s reports fault 0x%02X", j.name, j.faults);
    else if (needRun && j.mode != MODE_RUN) snprintf(why, sizeof why, "%s switched itself off (mode %u)", j.name, j.mode);
    else if (j.temp > MAX_TEMP) snprintf(why, sizeof why, "%s is at %.0f C", j.name, j.temp);
    else if (!(fabsf(a) <= j.limit + OVERSHOOT)) snprintf(why, sizeof why, "%s is at %.1f deg, past its limit", j.name, a);
    else if (!(fabsf(cmd[i]) <= j.limit)) snprintf(why, sizeof why, "%s target %.1f deg is past its limit", j.name, cmd[i]);
    else if (fabsf(a - cmd[i]) > MAX_LAG) snprintf(why, sizeof why, "%s is %.0f deg off target: blocked or too little torque", j.name, fabsf(a - cmd[i]));
    else { if (fabsf(j.torque) > j.peak) j.peak = fabsf(j.torque); continue; }
    return false;
  }
  if (wheelOn) {
    if (millis() - fb.ms > SILENCE_MS) { snprintf(why, sizeof why, "wheel stopped answering"); return false; }
    if (fb.fault) { snprintf(why, sizeof why, "wheel reports fault 0x%02X", fb.fault); return false; }
    if (abs(fb.rpm) > SPEED_CUTOFF) { snprintf(why, sizeof why, "wheel reached %d rpm", fb.rpm); return false; }
  }
  if (Serial.available()) { snprintf(why, sizeof why, "stopped by you"); return false; }
  if (!Serial) { snprintf(why, sizeof why, "Serial Monitor was closed"); return false; }
  return true;
}

float crouchHip(float kneeDeg) {           // hip angle that keeps the wheel under the hip
  float r = kneeDeg / DEG;
  return -atan2f(L2 * sinf(r), L1 + L2 * cosf(r)) * DEG;
}
void targets(char test, float x, float &h, float &k) {
  if ((test == 'b' || test == 'd') && !RIGHT_LEG) x = -x;   // the legs mirror each other: this keeps both knees bending backward
  h = test == 'h' ? x : test == 'b' || test == 'd' ? crouchHip(x) : 0;
  k = test == 'h' ? 0 : x;
}

uint32_t nextStep = 0;
bool step(float h, float k) {              // one 5 ms control step
  if (!safe(h, k, true)) return false;
  float cmd[2] = {h, k};
  for (int i = 0; i < 2; i++) { writeFloat(J[i], P_LOC_REF, rawFor(J[i], cmd[i])); askFor(J[i], P_MECH_POS); }
  if (wheelOn) wheelStep();
  nextStep += PERIOD_US;
  if ((int32_t)(micros() - nextStep) > 0) nextStep = micros();
  while ((int32_t)(micros() - nextStep) < 0) pump();
  static uint32_t shown = 0;
  if (millis() - shown >= 200) {
    shown = millis();
    Serial.printf("  hip %+7.1f deg %+5.2f Nm %2.0f C   knee %+7.1f deg %+5.2f Nm %2.0f C",
                  angle(hip), hip.torque, hip.temp, angle(knee), knee.torque, knee.temp);
    if (wheelOn) Serial.printf("   wheel %+4.0f rpm %+5.2f A", FORWARD * fb.rpm, FORWARD * fb.amps);
    Serial.println();
  }
  return true;
}

// Smooth move from x0 to x1, then hold for holdS seconds.
bool glide(char test, float x0, float x1, float holdS) {
  float d = max(0.3f, fabsf(x1 - x0) * 1.5708f / speedDps), h, k;
  uint32_t t0 = micros();
  for (;;) {
    float t = (micros() - t0) * 1e-6f, u = min(t / d, 1.0f);
    targets(test, x0 + (x1 - x0) * (1 - cosf(PI * u)) / 2, h, k);
    if (!step(h, k)) return false;
    if (t >= d + holdS) return true;
  }
}

bool rollWheel(float x, float rpm, float seconds) {        // hold the crouch while the wheel turns
  float h, k; targets('d', x, h, k);
  wheelWant = rpm;
  for (uint32_t t0 = millis(); millis() - t0 < seconds * 1000;) if (!step(h, k)) return false;
  return true;
}

bool switchOn(Joint &j, bool hipIsOn) {
  float hold = j.pos, hipHold = hip.pos;
  for (int tries = 1; tries <= 5; tries++) {
    j.mode = MODE_NONE;
    sendFrame(T_ENABLE, j.id, nullptr);
    for (int k = 0; k < 4; k++) {
      pumpFor(5);
      if (hipIsOn) { writeFloat(hip, P_LOC_REF, hipHold); askFor(hip, P_MECH_POS); }
      writeFloat(j, P_LOC_REF, hold); askFor(j, P_MECH_POS);
    }
    pumpFor(5);
    if (j.mode == MODE_RUN) { Serial.printf("  %s on (%d %s)\n", j.name, tries, tries == 1 ? "try" : "tries"); return true; }
  }
  snprintf(why, sizeof why, "%s would not switch on (mode %u, faults 0x%02X)", j.name, j.mode, j.faults);
  return false;
}

bool runTest(char test, float range) {
  if (test == 'd') {                                         // check the wheel before the leg moves
    if (!setMode(SPEED_LOOP)) return false;
    wheelNow = wheelWant = 0;
  }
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
    if (fabsf(angle(j)) > 5) { snprintf(why, sizeof why, "%s is at %.1f deg; let the leg hang straight first", j.name, angle(j)); return false; }
    if (!setFloat(j, P_LOC_REF, j.pos)) return false;        // target = where it already is
  }
  if (!switchOn(hip, false) || !switchOn(knee, true)) return false;

  if (test == 'd') { if (!drive(0) && !drive(0)) { snprintf(why, sizeof why, "wheel is not answering"); return false; } wheelOn = true; }
  float h0 = angle(hip), k0 = angle(knee);
  nextStep = micros();
  for (int i = 0; i <= 100; i++) {                           // ease from the hanging angle to exact zero
    float f = 1 - i / 100.0f;
    if (!step(h0 * f, k0 * f)) return false;
  }
  for (Joint &j : J) writeFloat(j, P_LIMIT_SPD, speedDps / DEG * 1.5f + 0.2f);

  if (test == 'd') {
    if (!glide('d', 0, range, 0.5f)) return false;
    Serial.println("  crouched, rolling the wheel");
    if (!rollWheel(range, demoRpm, 3.0f + fabsf(demoRpm) / WHEEL_RAMP)) return false;
    Serial.println("  stopping the wheel");
    if (!rollWheel(range, 0, 0.7f + fabsf(demoRpm) / WHEEL_RAMP)) return false;
    Serial.println("  standing back up");
    return glide('d', range, 0, 0.5f);
  }
  float pts[4] = {0, range, test == 'b' ? 0 : -range, 0};
  int n = test == 'b' ? 3 : 4;
  for (int i = 1; i < n; i++) {
    if (!glide(test, pts[i - 1], pts[i], 0.5f)) return false;
    float h, k; targets(test, pts[i], h, k);
    Serial.printf("  reached hip %+.1f (target %+.1f), knee %+.1f (target %+.1f)\n", angle(hip), h, angle(knee), k);
  }
  return true;
}

// ------------------------------------------------------------ commands
void showStatus() {
  uint32_t ecr = FLEXCANb_ECR(CAN1), conf = (FLEXCANb_ESR1(CAN1) >> 4) & 3;
  Serial.printf("CAN %s, send errors %lu, receive errors %lu\n", conf == 0 ? "healthy" : conf == 1 ? "ERROR PASSIVE" : "BUS OFF",
                (unsigned long)(ecr & 0xFF), (unsigned long)((ecr >> 8) & 0xFF));
  for (Joint &j : J) {
    float v;
    if (!readRaw(j, P_VBUS, &v)) Serial.printf("  %s (ID %u): NOT ANSWERING\n", j.name, j.id);
    else Serial.printf("  %s (ID %u): %.1f V, %+.1f deg%s\n", j.name, j.id, v, angle(j), zeroed ? "" : " (zero not set)");
  }
}

void setZero() {
  float first[2];
  for (int pass = 0; pass < 2; pass++) {
    for (int k = 0; k < 60; k++) { for (Joint &j : J) askFor(j, P_MECH_POS); pumpFor(5); }
    for (int i = 0; i < 2; i++) {
      if (!fresh(J[i])) { Serial.printf("Zero NOT set: %s is not answering.\n", J[i].name); return; }
      if (pass && fabsf(J[i].pos - first[i]) * DEG > 1) { Serial.println("Zero NOT set: hold the leg still and try again."); return; }
      first[i] = J[i].pos;
    }
  }
  for (Joint &j : J) j.zero = j.pos;
  zeroed = true;
  Serial.println("Zero set.");
}

void command(char c, float x, bool hasX) {
  if (c == 'z') setZero();
  else if (c == 's') showStatus();
  else if (c == 'a') live = !live;
  else if (c == 'x') { stopMotors(); Serial.println("Motors off."); }
  else if (c == 'v') {
    if (hasX && x > 0 && x <= 60) speedDps = x;
    Serial.printf("Speed %.0f deg/s (max 60)\n", speedDps);
  } else if (c == 'w') {
    if (hasX && fabsf(x) <= 100) demoRpm = x;
    Serial.printf("Demo wheel speed %.0f rpm (max 100)\n", demoRpm);
  } else if (c == 'k' || c == 'h' || c == 'b' || c == 'd') {
    float top = c == 'h' || c == 'd' ? 90 : 120;
    if (!hasX || !(x > 0 && x <= top)) { Serial.printf("Give a range from 1 to %.0f, for example: %c 10\n", top, c); return; }
    if (!zeroed) { Serial.println("Set zero first: let the leg hang still, then type z"); return; }
    Serial.printf("Moving %s, %.0f deg at %.0f deg/s. Any key + Enter stops.\n", c == 'k' ? "knee" : c == 'h' ? "hip" : c == 'd' ? "leg and wheel" : "both", x, speedDps);
    why[0] = 0;
    bool ok = runTest(c, x);
    stopMotors();
    if (ok) Serial.print("Done. "); else Serial.printf("STOPPED: %s. ", why);
    Serial.printf("Motors off. Peak torque hip %.2f Nm, knee %.2f Nm\n", hip.peak, knee.peak);
    while (Serial.available()) Serial.read();
  } else Serial.println("Commands: z  d 45  w 30  k 10  h 10  b 30  v 15  a  s  x");
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 4000) {}
  pinMode(LED_BUILTIN, OUTPUT);
  BUS.begin(115200);
  BUS.transmitterEnable(PIN_DE);
  can1.begin();
  can1.setBaudRate(1000000);
  can1.enableFIFO();
  can1.setFIFOFilter(ACCEPT_ALL);
  stopMotors();
  Serial.printf("\n%s leg (IDs %u and %u)", RIGHT_LEG ? "RIGHT" : "LEFT", hip.id, knee.id);
  Serial.println("\nleg_wheel ready, motors off. Commands: z  d 45  w 30  k 10  h 10  b 30  v 15  a  s  x");
}

void loop() {
  static uint32_t asked = 0, shown = 0;
  static char line[24]; static uint8_t n = 0;
  pump();
  if (millis() - asked >= 10) {
    asked = millis();
    for (Joint &j : J) askFor(j, P_MECH_POS);
    // A motor that loses power can come back with a different angle, so the old zero is no longer safe.
    if (zeroed && (!fresh(hip) || !fresh(knee))) {
      zeroed = false;
      Serial.println("Lost contact with a motor. Zero cleared: set it again with z");
    }
    digitalWrite(LED_BUILTIN, fresh(hip) && fresh(knee) ? (millis() / 500) & 1 : LOW);
  }
  if (live && millis() - shown >= 200) {
    shown = millis();
    if (fresh(hip) && fresh(knee)) Serial.printf("hip %+7.1f deg   knee %+7.1f deg%s\n", angle(hip), angle(knee), zeroed ? "" : "   (zero not set)");
    else Serial.println("no reply from a motor");
  }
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
