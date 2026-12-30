// direction_test.ino - Teensy 4.1: find every motor on the CAN bus and show which way it counts, motors OFF.
//
// Sends only "read parameter" requests. There is no enable, write or motion
// command anywhere in this file, so it cannot switch a motor on.
//
// Wiring: Teensy 3.3V -> transceiver 3V3, GND -> GND (also supply negative),
//         pin 22 -> CTX/TXD/D, pin 23 -> CRX/RXD/R, CANH/CANL -> motor bus.
//
// Serial Monitor commands (type the letter, press Enter):
//   z  zero all readings where the joints are now
//   f  find motors again
//
// Look at the leg from its OUTER side, turn one joint counterclockwise by hand,
// and note whether its number goes up (+) or down (-). Numbers are raw: no sign is applied.

#include <FlexCAN_T4.h>

FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16> can1;

const uint8_t HOST_ID = 0xFD, TYPE_READ = 17;
const uint16_t P_MECH_POS = 0x7019;

struct Motor { bool found; float pos, zero; uint32_t lastMs; };
Motor motors[128];                     // indexed by CAN ID
uint8_t found = 0;

void askPosition(uint8_t id) {
  CAN_message_t m;
  m.id = ((uint32_t)TYPE_READ << 24) | ((uint32_t)HOST_ID << 8) | id;
  m.flags.extended = 1;
  m.len = 8;
  memset(m.buf, 0, 8);
  m.buf[0] = P_MECH_POS & 0xFF;
  m.buf[1] = P_MECH_POS >> 8;
  can1.write(m);
}

void readReplies() {
  CAN_message_t m;
  while (can1.readFIFO(m)) {
    uint8_t type = (m.id >> 24) & 0x1F, status = (m.id >> 16) & 0xFF, from = (m.id >> 8) & 0xFF;
    if (!m.flags.extended || type != TYPE_READ || m.len != 8 || status != 0 || from < 1 || from > 127) continue;
    if ((m.buf[0] | (m.buf[1] << 8)) != P_MECH_POS) continue;
    Motor &j = motors[from];
    memcpy(&j.pos, &m.buf[4], 4);
    j.lastMs = millis();
    if (!j.found) { j.found = true; j.zero = j.pos; found++; }
  }
}

const char *nameOf(uint8_t id) {
  switch (id) {
    case 1: return "right hip";
    case 2: return "left hip";
    case 3: return "right knee";
    case 4: return "left knee";
    default: return "ID not set for PLVR";
  }
}

void findMotors() {
  memset(motors, 0, sizeof(motors));
  found = 0;
  Serial.println("Looking for motors on IDs 1-127...");
  for (uint8_t id = 1; id <= 127; id++) {
    askPosition(id);
    elapsedMillis t;
    while (t < 5) readReplies();
  }
  for (uint8_t id = 1; id <= 127; id++)
    if (motors[id].found) {
      motors[id].lastMs = millis();    // the scan takes a while, so do not count it as silence
      Serial.printf("  found ID %u (%s)\n", id, nameOf(id));
    }
  if (!found) {
    uint32_t tx = FLEXCANb_ECR(CAN1) & 0xFF, conf = (FLEXCANb_ESR1(CAN1) >> 4) & 3;
    Serial.println(tx >= 96 || conf
      ? "  None. Nothing acknowledges our messages: check motor power, CANH/CANL, GND, 3.3V, pins 22/23."
      : "  None, though something is on the bus. Type f to try again.");
  } else Serial.println("Turn one joint counterclockwise, seen from the leg's outer side.");
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 4000) {}
  can1.begin();
  can1.setBaudRate(1000000);
  can1.enableFIFO();
  can1.setFIFOFilter(ACCEPT_ALL);
  Serial.println("\ndirection_test: motors stay off. z = zero, f = find again");
  findMotors();
}

elapsedMillis sinceAsk, sincePrint;

void loop() {
  readReplies();
  if (sinceAsk >= 20) {
    sinceAsk = 0;
    for (uint8_t id = 1; id <= 127; id++) if (motors[id].found) askPosition(id);
  }
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'f') findMotors();
    if (c == 'z') {
      for (Motor &j : motors) j.zero = j.pos;
      Serial.println("Zeroed.");
    }
  }
  if (sincePrint >= 250 && found) {
    sincePrint = 0;
    for (uint8_t id = 1; id <= 127; id++) {
      Motor &j = motors[id];
      if (!j.found) continue;
      float d = (j.pos - j.zero) * 57.29578f;
      if (millis() - j.lastMs > 300) Serial.printf("%s (ID %u) stopped answering   ", nameOf(id), id);
      else Serial.printf("%s (ID %u) %+7.1f deg %s   ", nameOf(id), id, d, d > 5 ? "UP  " : d < -5 ? "DOWN" : "    ");
    }
    Serial.println();
  }
}
