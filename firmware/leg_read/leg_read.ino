// leg_read.ino - Teensy 4.1, stage 1: read both joints of one leg, motors OFF.
//
// Sends only "read parameter" requests. There is no enable, write or motion
// command anywhere in this file, so it cannot switch a motor on.
//
// Wiring: Teensy 3.3V -> transceiver 3V3, GND -> GND (also supply negative),
//         pin 22 -> CTX/TXD/D, pin 23 -> CRX/RXD/R, CANH/CANL -> motor bus.
//
// Serial Monitor commands (type the letter, press Enter):
//   z  set zero, with the leg hanging straight down and still
//   s  show link status in detail

// ---- Which leg is connected? true = right leg (IDs 1 and 3), false = left leg (IDs 2 and 4) ----
const bool RIGHT_LEG = true;

#include <FlexCAN_T4.h>

FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> can1;

const uint8_t HOST_ID = 0xFD;
const uint8_t TYPE_READ = 17;
const uint16_t P_MECH_POS = 0x7019, P_VBUS = 0x701C;

struct Joint {
  const char *name;
  uint8_t id;
  float sign;            // +1 or -1 so that counterclockwise is positive
  float pos, zero, vbus; // rad, rad, V
  bool havePos, haveVbus;
  uint32_t lastMs, asked, answered;
};

Joint joints[] = {
  {"hip",  RIGHT_LEG ? 1 : 2, -1.0f, 0, 0, 0, false, false, 0, 0, 0},
  {"knee", RIGHT_LEG ? 3 : 4, +1.0f, 0, 0, 0, false, false, 0, 0, 0},
};

bool zeroed = false;
uint32_t otherFrames = 0, refused = 0;
elapsedMillis sincePrint, sinceVbus;
elapsedMicros sinceAsk;
uint8_t nextJoint = 0;

void askFor(Joint &j, uint16_t index) {
  CAN_message_t m;
  m.id = ((uint32_t)TYPE_READ << 24) | ((uint32_t)HOST_ID << 8) | j.id;
  m.flags.extended = 1;
  m.len = 8;
  memset(m.buf, 0, 8);
  m.buf[0] = index & 0xFF;
  m.buf[1] = index >> 8;
  can1.write(m);
}

void handle(const CAN_message_t &m) {
  uint8_t type = (m.id >> 24) & 0x1F, status = (m.id >> 16) & 0xFF, from = (m.id >> 8) & 0xFF;
  if (!m.flags.extended || type != TYPE_READ || m.len != 8) { otherFrames++; return; }
  if (status != 0) { refused++; return; }
  uint16_t index = m.buf[0] | (m.buf[1] << 8);
  float v;
  memcpy(&v, &m.buf[4], 4);
  for (Joint &j : joints) {
    if (j.id != from) continue;
    if (index == P_MECH_POS) { j.pos = v; j.havePos = true; j.lastMs = millis(); j.answered++; }
    if (index == P_VBUS) { j.vbus = v; j.haveVbus = true; }
  }
}

bool fresh(const Joint &j) { return j.havePos && millis() - j.lastMs < 250; }
float degrees_(const Joint &j) { return j.sign * (j.pos - j.zero) * 57.29578f; }

void showStatus() {
  uint32_t ecr = FLEXCANb_ECR(CAN1), esr = FLEXCANb_ESR1(CAN1);
  uint32_t tx = ecr & 0xFF, rx = (ecr >> 8) & 0xFF, conf = (esr >> 4) & 3;
  Serial.printf("CAN: %s, send errors %lu, receive errors %lu, other frames %lu, refused reads %lu\n",
                conf == 0 ? "healthy" : conf == 1 ? "ERROR PASSIVE" : "BUS OFF", tx, rx, otherFrames, refused);
  for (Joint &j : joints) {
    Serial.printf("  %s (ID %u): answered %lu of %lu", j.name, j.id, j.answered, j.asked);
    if (j.haveVbus) Serial.printf(", supply %.1f V", j.vbus);
    Serial.println(fresh(j) ? "" : "  NOT ANSWERING NOW");
  }
  if (!fresh(joints[0]) && !fresh(joints[1])) {
    if (tx >= 96 || conf) Serial.println("  Nothing acknowledges our messages: check motor power, CANH/CANL, GND, 3.3V, pins 22/23.");
    else Serial.println("  Messages go out but no replies: check the motor IDs.");
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 4000) {}
  pinMode(LED_BUILTIN, OUTPUT);
  can1.begin();
  can1.setBaudRate(1000000);
  can1.enableFIFO();
  can1.setFIFOFilter(ACCEPT_ALL);
  Serial.printf("\n%s leg (IDs %u and %u)", RIGHT_LEG ? "RIGHT" : "LEFT", joints[0].id, joints[1].id);
  Serial.println("\nleg_read: motors stay off. z = set zero, s = status");
}

void loop() {
  CAN_message_t m;
  while (can1.readFIFO(m)) handle(m);

  if (sinceAsk >= 2500) {              // each joint is read 200 times a second
    sinceAsk = 0;
    Joint &j = joints[nextJoint];
    nextJoint ^= 1;
    askFor(j, P_MECH_POS);
    j.asked++;
  }
  if (sinceVbus >= 1000) {
    sinceVbus = 0;
    for (Joint &j : joints) askFor(j, P_VBUS);
  }

  while (Serial.available()) {
    char c = Serial.read();
    if (c == 's') showStatus();
    if (c == 'z') {
      if (fresh(joints[0]) && fresh(joints[1])) {
        for (Joint &j : joints) j.zero = j.pos;
        zeroed = true;
        Serial.println("Zero set.");
      } else Serial.println("Zero NOT set: both joints must be answering.");
    }
  }

  if (sincePrint >= 200) {
    sincePrint = 0;
    bool ok = fresh(joints[0]) && fresh(joints[1]);
    digitalWrite(LED_BUILTIN, ok ? (millis() / 500) & 1 : LOW);   // blinking = both joints answering
    for (Joint &j : joints) {
      if (fresh(j)) Serial.printf("%s %+7.1f deg   ", j.name, degrees_(j));
      else Serial.printf("%s   no reply   ", j.name);
    }
    Serial.println(zeroed ? "" : "(zero not set)");
    static uint8_t bad = 0;
    bad = ok ? 0 : bad + 1;
    if (bad >= 15) { bad = 0; showStatus(); }                     // explain every 3 s while failing
  }
}
