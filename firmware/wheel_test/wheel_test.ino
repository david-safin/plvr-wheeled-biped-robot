// wheel_test.ino - Teensy 4.1 + MAX3485 + one Waveshare DDSM315 wheel motor.
//
// Wiring, Teensy -> MAX3485 board:  3.3V -> VCC, GND -> GND, pin 4 -> EN (or DE and RE joined),
//   pin 1 -> the chip's input, DI (leg 4),  pin 0 -> the chip's output, RO (leg 1).
//   Boards marked RXD/TXD: usually pin 1 -> RXD and pin 0 -> TXD. Check with a meter against the chip legs.
//   MAX3485 A -> motor A, B -> motor B. Motor GND, supply negative and Teensy GND all joined.
//
// Serial Monitor commands (then Enter). The wheel must be off the ground and free to turn.
//   f       find the motor (only one connected)
//   s       status: speed, position, current, temperature
//   w 30    spin at 30 rpm for 3 s, then stop     (max 100, negative = other way)
//   t 0.2   push with 0.2 A for 1 s, then coast   (max 0.5, negative = other way)
//   x       STOP. While moving, any key + Enter stops.

#define BUS Serial1
const int PIN_DE = 4;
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
  if (!id) { Serial.println("No motor found. Check: motor power on, A and B (try swapping them), shared GND, pins 0, 1 and 4."); return false; }
  Serial.printf("Found the motor at ID %u.\n", id);
  return true;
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

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 4000) {}
  BUS.begin(115200);
  BUS.transmitterEnable(PIN_DE);
  pinMode(LED_BUILTIN, OUTPUT);
  Serial.println("\nwheel_test ready. Commands: f  s  w 30  t 0.2  x");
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
    } else Serial.println("Commands: f  s  w 30  t 0.2  x");
  }
}
