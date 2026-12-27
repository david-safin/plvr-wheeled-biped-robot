// wheel_test.ino - Teensy 4.1 + MAX3485 + one Waveshare DDSM315 wheel motor.
//
// Wiring, Teensy -> MAX3485 board:  3.3V -> VCC, GND -> GND, pin 4 -> EN (or DE and RE joined),
//   pin 1 -> the chip's input, DI (leg 4),  pin 0 -> the chip's output, RO (leg 1).
//   Boards marked RXD/TXD: usually pin 1 -> RXD and pin 0 -> TXD. Check with a meter against the chip legs.
//   MAX3485 A -> motor A, B -> motor B. Motor GND, supply negative and Teensy GND all joined.
//
// Serial Monitor commands (then Enter). The wheel must be off the ground and free to turn.
//   f       find the motor (only one connected)
//   d       wiring check, wheel does not move (use it when f finds nothing)
//   s       status: speed, position, current, temperature
//   w 30    spin at 30 rpm for 3 s, then stop     (max 100, negative = other way)
//   t 0.2   push with 0.2 A for up to 1 s, then coast   (max 0.5, negative = other way)
//   i 2     set the motor's ID to 1 (left wheel) or 2 (right wheel), saved in the motor. Only one connected.
//   x       STOP. While moving, any key + Enter stops.

#define BUS Serial1
const int PIN_RX = 0, PIN_TX = 1, PIN_DE = 4;
const uint32_t PERIOD_US = 5000, SILENCE_MS = 100;
const float AMPS_PER_COUNT = 8.0f / 32767.0f;
const int SPEED_CUTOFF = 150, MAX_TEMP = 60;               // rpm, deg C
enum : uint8_t { CURRENT_LOOP = 1, SPEED_LOOP = 2 };

uint8_t id = 0;
struct { uint8_t mode, fault; float amps; int rpm; float deg; uint32_t ms; } fb;
int tempC = 0;
uint32_t asked = 0, answered = 0;
char why[80];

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
  asked++;
  int n = 0;
  uint32_t t = micros();
  while (micros() - t < waitUs) {
    if (!BUS.available()) continue;
    if (n == 10) { memmove(reply, reply + 1, 9); n = 9; }  // slide along until a frame checks out
    reply[n++] = BUS.read();
    if (n == 10 && crc8(reply, 9) == reply[9] && memcmp(reply, f, 10) != 0) { answered++; return true; }   // skip our own echo
  }
  return false;
}
int16_t s16(const uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }

bool drive(int16_t value) {                                // rpm in speed loop, counts in current loop
  uint8_t f[10] = {id, 0x64, (uint8_t)(value >> 8), (uint8_t)value, 0, 0, 0, 0, 0, 0}, r[10];
  if (!exchange(f, r, 4000) || r[0] != id) return false;
  fb.mode = r[1]; fb.amps = s16(r + 2) * AMPS_PER_COUNT; fb.rpm = s16(r + 4);
  fb.deg = (uint16_t)s16(r + 6) * 360.0f / 32767.0f; fb.fault = r[8]; fb.ms = millis();
  return true;
}
bool readTemp() {
  uint8_t f[10] = {id, 0x74, 0, 0, 0, 0, 0, 0, 0, 0}, r[10];
  if (!exchange(f, r, 5000) || r[0] != id) return false;
  tempC = r[6]; fb.fault = r[8];
  return true;
}
bool setMode(uint8_t mode) {                               // confirmed by the mode byte in the next reply
  for (int k = 0; k < 6; k++) {
    uint8_t on[10] = {id, 0xA0, 0x08, 0, 0, 0, 0, 0, 0, 0};
    exchange(on, nullptr, 0); delay(10);
    // Waveshare's page shows the mode code in the last byte; its enable example puts it in byte 2. Try both.
    uint8_t m[10] = {id, 0xA0, (uint8_t)(k & 1 ? mode : 0), 0, 0, 0, 0, 0, 0, mode};
    exchange(m, nullptr, 0, k & 1); delay(10);
    if (drive(0) && fb.mode == mode) return true;
    delay(5);
  }
  snprintf(why, sizeof why, "motor did not accept mode %u (reports %u)", mode, fb.mode);
  return false;
}
void stopWheel() {
  for (int k = 0; k < 5; k++) { drive(0); delay(3); }      // speed 0 or current 0, whichever loop is on
}

bool find() {
  uint8_t f[10] = {0xC8, 0x64, 0, 0, 0, 0, 0, 0, 0, 0}, r[10];
  for (int k = 0; k < 5; k++) if (exchange(f, r, 20000)) { id = r[0]; break; } else delay(10);
  if (!id) { Serial.println("No motor found. Check: motor power on, A and B (try swapping them), shared GND, pins 0, 1 and 4. Send d for a wiring check."); return false; }
  Serial.printf("Found the motor at ID %u.\n", id);
  return true;
}
void setId(uint8_t want) {
  if (!find()) return;
  if (id == want) { Serial.println("It already has that ID."); return; }
  uint8_t f[10] = {0xAA, 0x55, 0x53, want, 0, 0, 0, 0, 0, 0};
  for (int k = 0; k < 5; k++) { exchange(f, nullptr, 0); delay(20); }
  delay(200);
  id = 0;
  if (find() && id == want) Serial.println("ID changed. Turn motor power off and on, then send f to confirm it was saved.");
  else Serial.println("The ID did not change. Turn motor power off and on, then try again.");
}
void status() {
  if (!id && !find()) return;
  if (!drive(0) || !readTemp()) { Serial.println("Motor is not answering."); return; }
  Serial.printf("ID %u, mode %u, %d rpm, %.1f deg, %.2f A, %d C, fault 0x%02X, answered %lu of %lu\n", id, fb.mode, fb.rpm, fb.deg,
                fb.amps, tempC, fb.fault, (unsigned long)answered, (unsigned long)asked);
}

bool run(uint8_t mode, float want, float seconds) {
  if (!readTemp()) { snprintf(why, sizeof why, "motor is not answering"); return false; }
  if (!setMode(mode)) return false;
  asked = answered = 0;
  fb.ms = millis();
  uint32_t t0 = millis(), next = micros(), shown = 0, warm = millis();
  while (millis() - t0 < seconds * 1000) {
    float ramp = min(1.0f, (millis() - t0) / 500.0f);      // half a second to full command
    drive(mode == SPEED_LOOP ? lroundf(want * ramp) : lroundf(want * ramp / AMPS_PER_COUNT));
    if (millis() - warm > 500) { warm = millis(); readTemp(); }
    if (millis() - fb.ms > SILENCE_MS) { snprintf(why, sizeof why, "motor stopped answering"); return false; }
    if (fb.fault) { snprintf(why, sizeof why, "motor reports fault 0x%02X", fb.fault); return false; }
    if (tempC > MAX_TEMP) { snprintf(why, sizeof why, "motor is at %d C", tempC); return false; }
    if (mode == CURRENT_LOOP && abs(fb.rpm) > SPEED_CUTOFF) { Serial.printf("  Reached %d rpm: push over (normal for a free wheel).\n", fb.rpm); return true; }
    if (abs(fb.rpm) > SPEED_CUTOFF) { snprintf(why, sizeof why, "reached %d rpm, over the %d rpm cutoff", fb.rpm, SPEED_CUTOFF); return false; }
    if (Serial.available()) { snprintf(why, sizeof why, "stopped by you"); return false; }
    if (!Serial) { snprintf(why, sizeof why, "Serial Monitor was closed"); return false; }
    if (millis() - shown >= 200) { shown = millis(); Serial.printf("  %+4d rpm  %+5.2f A  %6.1f deg\n", fb.rpm, fb.amps, fb.deg); }
    next += PERIOD_US;
    if ((int32_t)(micros() - next) > 0) next = micros();
    while ((int32_t)(micros() - next) < 0) {}
  }
  return true;
}

// ---- wiring check ----
// The chip's output (RO) drives its wire only while EN is low. A driven wire ignores the Teensy's weak pull resistors.
bool isDriven(int pin) {
  pinMode(pin, INPUT_PULLUP); delay(3); bool up = digitalRead(pin);
  pinMode(pin, INPUT_PULLDOWN); delay(3); bool down = digitalRead(pin);
  return up == down;
}
bool looksLikeOutput(int pin) {
  digitalWrite(PIN_DE, LOW); delay(3); bool listening = isDriven(pin);
  digitalWrite(PIN_DE, HIGH); delay(3); bool sending = isDriven(pin);
  digitalWrite(PIN_DE, LOW);
  return listening && !sending;
}
bool pauseFor(uint32_t ms) {                               // false if a key was sent
  while (Serial.available()) Serial.read();
  uint32_t t = millis();
  while (millis() - t < ms) if (Serial.available()) { delay(5); while (Serial.available()) Serial.read(); return false; }
  return true;
}
void openBus() { BUS.begin(115200); BUS.transmitterEnable(PIN_DE); }

void wiringCheck() {
  BUS.end();
  pinMode(PIN_DE, OUTPUT);
  pinMode(PIN_TX, INPUT);
  bool rxOk = looksLikeOutput(PIN_RX), txOk = looksLikeOutput(PIN_TX);
  Serial.println("1) Teensy to MAX3485:");
  if (rxOk && !txOk) Serial.println("   GOOD. Pin 0 is on the chip's output, and EN and 3.3V work.");
  else if (txOk && !rxOk) Serial.println("   SWAPPED. Swap the wires on Teensy pins 0 and 1, then send d again.");
  else Serial.println("   BAD. The chip's output is on neither pin. Check VCC = 3.3V, GND, pin 4 -> EN, and pins 0 and 1.");
  if (rxOk && !txOk) {
    pinMode(PIN_TX, OUTPUT);
    digitalWrite(PIN_DE, HIGH);
    Serial.println("2) Meter on DC volts, red on A, black on B, at the motor's data plug. Any key + Enter moves on.");
    digitalWrite(PIN_TX, HIGH);
    Serial.println("   Now it should read about +1.5 to +3.3 V (20 s)...");
    pauseFor(20000);
    digitalWrite(PIN_TX, LOW);
    Serial.println("   Now the same with a minus sign (20 s)...");
    pauseFor(20000);
    digitalWrite(PIN_TX, HIGH);
    digitalWrite(PIN_DE, LOW);
  }
  openBus();
  delay(20);
  if (rxOk && !txOk) {
    Serial.println("3) Asking the motor three ways:");
    const uint8_t who[3] = {0xC8, 1, 2}, what[3] = {0x64, 0x74, 0x74};
    for (int k = 0; k < 3; k++) {
      uint8_t f[10] = {who[k], what[k], 0, 0, 0, 0, 0, 0, 0, 0};
      f[9] = crc8(f, 9);
      while (BUS.available()) BUS.read();
      BUS.write(f, 10);
      BUS.flush();
      Serial.printf("   %s:", k == 0 ? "any ID" : k == 1 ? "ID 1" : "ID 2");
      int n = 0;
      uint32_t t = millis();
      while (millis() - t < 50) if (BUS.available()) { uint8_t b = BUS.read(); if (n++ < 20) Serial.printf(" %02X", b); }
      Serial.println(n ? "" : " nothing");
    }
  }
  Serial.println("Wiring check finished.");
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 4000) {}
  openBus();
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.println("\nwheel_test ready. Commands: f  d  s  w 30  t 0.2  i 2  x");
  find();
}

void loop() {
  static char line[24]; static uint8_t n = 0;
  digitalWrite(LED_BUILTIN, id && (millis() / 500) & 1);
  while (Serial.available()) {
    char c = Serial.read();
    if (c != '\n' && c != '\r') { if (n < sizeof line - 1) line[n++] = c; continue; }
    if (!n) continue;
    line[n] = 0; n = 0;
    delay(5);
    while (Serial.available() && (Serial.peek() == '\n' || Serial.peek() == '\r')) Serial.read();
    char k = tolower(line[0]), *end; float x = strtof(line + 1, &end); bool hasX = end != line + 1;
    if (k == 'f') { id = 0; find(); }
    else if (k == 'd') wiringCheck();
    else if (k == 'i') {
      if (hasX && (x == 1 || x == 2)) setId((uint8_t)x);
      else Serial.println("Use i 1 for the left wheel or i 2 for the right wheel.");
    }
    else if (k == 's') status();
    else if (k == 'x') { if (id) stopWheel(); Serial.println("Stopped."); }
    else if (k == 'w' || k == 't') {
      float top = k == 'w' ? 100 : 0.5f;
      if (!id) { Serial.println("No motor yet. Send f."); continue; }
      if (!hasX || !(fabsf(x) <= top) || x == 0) { Serial.printf("Give a value up to %g, for example: %s\n", top, k == 'w' ? "w 30" : "t 0.2"); continue; }
      Serial.println("Moving. Any key + Enter stops.");
      bool ok = run(k == 'w' ? SPEED_LOOP : CURRENT_LOOP, x, k == 'w' ? 3 : 1);
      uint32_t a = answered, b = asked;
      stopWheel();
      if (ok) Serial.print("Done. "); else Serial.printf("STOPPED: %s. ", why);
      Serial.printf("Motor answered %lu of %lu.\n", (unsigned long)a, (unsigned long)b);
      while (Serial.available()) Serial.read();
    } else Serial.println("Commands: f  d  s  w 30  t 0.2  i 2  x");
  }
}
