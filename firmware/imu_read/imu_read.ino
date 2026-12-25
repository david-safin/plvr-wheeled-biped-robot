// imu_read.ino - Teensy 4.1 + GY-BNO08X (BNO085) over I2C. Shows tilt live.
// Library: "SparkFun BNO08x Cortex Based IMU" (Library Manager).
//
// Wiring: VCC 3.3V, GND GND, SCL 19, SDA 18, INT 2, RST 3. Others empty.
//
// Serial Monitor commands (then Enter):
//   s  how many readings arrive per second
//   n  noise test: keep the board still for 5 seconds
//   p  pause / resume the live lines

#include <Wire.h>
#include <SparkFun_BNO08x_Arduino_Library.h>

const int PIN_INT = 2, PIN_RST = 3;
const float DEG = 57.29578f;

BNO08x imu;
bool working = false, paused = false, intWorks = false;
float rollDeg = 0, pitchDeg = 0, rate[3] = {0, 0, 0};       // degrees, degrees per second
uint32_t nAngle = 0, nGyro = 0, perAngle = 0, perGyro = 0;  // readings: running count, last full second
uint32_t resets = 0, lastAngleMs = 0, noiseEnd = 0;
float lo[3], hi[3];

bool startReports() {
  // Game rotation vector = gyro + accelerometer, no compass, so motor magnets can't disturb it.
  bool a = imu.enableGameRotationVector(5);                 // every 5 ms = 200 per second
  bool b = imu.enableGyro(5);
  return a && b;
}

void scanBus() {
  int found = 0;
  Serial.print("  I2C scan found:");
  for (uint8_t a = 8; a < 120; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); found++; }
  }
  Serial.println(found ? "  (the IMU should be 0x4A or 0x4B)" : " nothing. Check VCC, GND, SDA = 18, SCL = 19 and those solder joints.");
}

// Reset the chip and report what the INT and RST wires really do.
void resetChip() {
  pinMode(PIN_INT, INPUT_PULLUP);
  pinMode(PIN_RST, OUTPUT);
  digitalWrite(PIN_RST, LOW); delay(20);
  int whileHeld = digitalRead(PIN_INT);
  digitalWrite(PIN_RST, HIGH);
  uint32_t t = millis();
  while (digitalRead(PIN_INT) == HIGH && millis() - t < 600) {}
  uint32_t took = millis() - t;
  intWorks = whileHeld == HIGH && took < 600;
  if (intWorks) Serial.printf("  INT wire OK: chip signalled %lu ms after reset.\n", (unsigned long)took);
  else if (whileHeld == LOW) Serial.println("  INT was low during reset: INT (2) or RST (3) may be wrong or loose. Carrying on without INT.");
  else Serial.println("  INT never went low: check INT (2) and RST (3). Carrying on without INT.");
  delay(100);
}

void showHeader(uint8_t address) {         // first 4 bytes of whatever the chip wants to say
  int n = Wire.requestFrom(address, (uint8_t)4);
  Serial.printf("  0x%02X answers. First bytes:", address);
  if (!n) Serial.print(" none");
  while (Wire.available()) Serial.printf(" %02X", Wire.read());
  Serial.println();
}

bool startImu() {
  bool seen = false;
  for (uint32_t clock : {400000, 100000}) {
    Wire.setClock(clock);
    resetChip();
    for (uint8_t address : {0x4A, 0x4B}) {
      Wire.beginTransmission(address);
      if (Wire.endTransmission() != 0) continue;
      seen = true;
      showHeader(address);
      if (imu.begin(address, Wire) && startReports()) {     // no INT/RST: the library must not wait on them
        imu.wasReset();
        lastAngleMs = millis();
        Serial.printf("IMU ready at 0x%02X, %lu kHz.\n", address, (unsigned long)(clock / 1000));
        return true;
      }
      sh2_close();                                          // free the library's only slot so a retry can work
      Serial.printf("  Did not start at %lu kHz.\n", (unsigned long)(clock / 1000));
    }
  }
  if (!seen) scanBus();
  return false;
}

void takeReading() {
  if (!imu.getSensorEvent()) return;
  uint8_t id = imu.getSensorEventID();
  if (id == SENSOR_REPORTID_GAME_ROTATION_VECTOR) {
    float x = imu.getGameQuatI(), y = imu.getGameQuatJ(), z = imu.getGameQuatK(), w = imu.getGameQuatReal();
    rollDeg = atan2f(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) * DEG;
    pitchDeg = asinf(constrain(2 * (w * y - z * x), -1.0f, 1.0f)) * DEG;
    lastAngleMs = millis();
    nAngle++;
  } else if (id == SENSOR_REPORTID_GYROSCOPE_CALIBRATED) {
    rate[0] = imu.getGyroX() * DEG; rate[1] = imu.getGyroY() * DEG; rate[2] = imu.getGyroZ() * DEG;
    nGyro++;
  }
  if (noiseEnd) {
    float v[3] = {rollDeg, pitchDeg, max(fabsf(rate[0]), max(fabsf(rate[1]), fabsf(rate[2])))};
    for (int i = 0; i < 3; i++) { lo[i] = min(lo[i], v[i]); hi[i] = max(hi[i], v[i]); }
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 4000) {}
  pinMode(LED_BUILTIN, OUTPUT);
  Wire.begin();
  Serial.println("\nimu_read starting...");
  working = startImu();
}

void loop() {
  static uint32_t shown = 0, second = 0, retry = 0;

  if (!working) {
    digitalWrite(LED_BUILTIN, LOW);
    if (millis() - retry > 3000) { retry = millis(); Serial.println("Trying again..."); working = startImu(); retry = millis(); }
    return;
  }

  static uint32_t polled = 0;
  if (intWorks ? digitalRead(PIN_INT) == LOW : micros() - polled >= 1000) {   // INT low = a reading is waiting
    polled = micros();
    takeReading();
  }
  if (imu.wasReset()) { resets++; Serial.println("IMU restarted itself. If this repeats, check its power wires."); startReports(); }
  if (millis() - lastAngleMs > 1000) { Serial.println("IMU went quiet."); sh2_close(); working = false; return; }

  if (millis() - second >= 1000) {
    second = millis();
    perAngle = nAngle; perGyro = nGyro; nAngle = nGyro = 0;
  }
  if (noiseEnd && millis() > noiseEnd) {
    noiseEnd = 0;
    Serial.printf("Noise over 5 s, held still: roll wandered %.2f deg, pitch %.2f deg, fastest rate %.2f deg/s\n", hi[0] - lo[0], hi[1] - lo[1], hi[2]);
  }
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'p') paused = !paused;
    if (c == 's') Serial.printf("Angle readings %lu per second, rate readings %lu per second, restarts %lu\n",
                                (unsigned long)perAngle, (unsigned long)perGyro, (unsigned long)resets);
    if (c == 'n') {
      Serial.println("Keep it still...");
      for (int i = 0; i < 3; i++) { lo[i] = 1e9f; hi[i] = -1e9f; }
      noiseEnd = millis() + 5000;
    }
  }
  if (!paused && !noiseEnd && millis() - shown >= 200) {
    shown = millis();
    digitalWrite(LED_BUILTIN, (millis() / 500) & 1);
    Serial.printf("roll %+7.1f deg   pitch %+7.1f deg   |  turning x %+7.1f  y %+7.1f  z %+7.1f deg/s\n",
                  rollDeg, pitchDeg, rate[0], rate[1], rate[2]);
  }
}
