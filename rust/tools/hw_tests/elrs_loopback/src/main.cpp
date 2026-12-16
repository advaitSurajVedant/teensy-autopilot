// ELRS loopback test for two RadioMaster XR1 Nanos.
//
// XR1 "A" is flashed as a transmitter (ExpressLRS Configurator: Flash RX as TX,
// full duplex) and XR1 "B" stays a receiver. The Teensy plays the radio handset
// for A and the flight controller for B: it sends stick values to A over CRSF,
// A sends them over the air to B, B sends them back to the Teensy, and the
// Teensy checks they match. B's telemetry goes the other way (B -> A), so one
// run exercises both radios in both directions.
//
// Wiring (see README.md):
//   A 5V -> 5 V, A GND -> GND, A RX <- pin 17 (TX4), A TX -> pin 16 (RX4)
//   B 5V -> 5 V, B GND -> GND, B RX <- pin 1 (TX1),  B TX -> pin 0 (RX1)
// (Both XR1s may run from a bench supply instead of VIN: its ground must be joined
// to the Teensy's GND.)
//
// Output: one status line per second on the USB serial monitor, then PASS.

#include <Arduino.h>

#define TX_PORT Serial4                   // XR1 "A", flashed as a transmitter
#define RX_PORT Serial1                   // XR1 "B", the receiver (pins 0/1)
const uint32_t TX_BAUD = 400000;          // ELRS TX modules autobaud; 400k is the standard handset rate
const uint32_t RX_BAUD = 420000;          // ELRS receiver default CRSF baud
const uint32_t RC_PERIOD_US = 4000;       // send sticks at 250 Hz, like a handset
const uint32_t STEP_MS = 500;             // new stick values every 0.5 s
const uint32_t SETTLE_MS = 150;           // ignore the first 150 ms after a change (latency)
const int TOLERANCE = 5;                  // CRSF units; ELRS sends sticks with 10-bit resolution
const int LED = 13;

// ---------------------------------------------------------------- CRSF
const uint8_t ADDR_FC = 0xC8, ADDR_HANDSET = 0xEA, ADDR_TX_MODULE = 0xEE;
const uint8_t TYPE_LINK_STATS = 0x14, TYPE_RC = 0x16;
const uint16_t CRSF_MIN = 172, CRSF_MID = 992, CRSF_MAX = 1811;

uint8_t crc8(const uint8_t *p, size_t n) {
  uint8_t crc = 0;
  while (n--) {
    crc ^= *p++;
    for (int i = 0; i < 8; i++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
  }
  return crc;
}

// 16 channels x 11 bits, little-endian bit order.
void packChannels(const uint16_t ch[16], uint8_t out[22]) {
  memset(out, 0, 22);
  uint32_t bit = 0;
  for (int i = 0; i < 16; i++)
    for (int b = 0; b < 11; b++, bit++)
      if (ch[i] & (1u << b)) out[bit / 8] |= (uint8_t)(1u << (bit % 8));
}

void unpackChannels(const uint8_t in[22], uint16_t ch[16]) {
  uint32_t bit = 0;
  for (int i = 0; i < 16; i++) {
    ch[i] = 0;
    for (int b = 0; b < 11; b++, bit++)
      if (in[bit / 8] & (1u << (bit % 8))) ch[i] |= (uint16_t)(1u << b);
  }
}

void sendRc(const uint16_t ch[16]) {
  uint8_t f[26] = {ADDR_TX_MODULE, 24, TYPE_RC};
  packChannels(ch, f + 3);
  f[25] = crc8(f + 2, 23);  // CRC covers type + payload
  TX_PORT.write(f, sizeof f);
}

// Collects bytes into CRSF frames: [addr, len, type, payload..., crc].
struct Parser {
  uint8_t buf[66];
  uint8_t n = 0;
  uint32_t bytes = 0, frames = 0, badCrc = 0;

  // True when buf holds a whole frame with a good CRC.
  bool feed(uint8_t b) {
    bytes++;
    if (n == 0) {
      if (b == ADDR_FC || b == ADDR_HANDSET || b == ADDR_TX_MODULE) buf[n++] = b;
      return false;
    }
    if (n == 1 && (b < 2 || b > 62)) {  // impossible length: resync
      n = 0;
      return false;
    }
    buf[n++] = b;
    if (n < 2 || n < (uint8_t)(buf[1] + 2)) return false;
    n = 0;
    if (crc8(buf + 2, buf[1] - 1) != buf[buf[1] + 1]) {
      badCrc++;
      return false;
    }
    frames++;
    return true;
  }
  uint8_t type() const { return buf[2]; }
  const uint8_t *payload() const { return buf + 3; }
};

struct LinkStats {
  bool seen = false;
  int up_rssi1 = 0, up_rssi2 = 0, up_lq = 0, up_snr = 0, down_rssi = 0, down_lq = 0, down_snr = 0;
  void read(const uint8_t *p) {
    seen = true;
    up_rssi1 = -(int)p[0];
    up_rssi2 = -(int)p[1];
    up_lq = p[2];
    up_snr = (int8_t)p[3];
    down_rssi = -(int)p[7];
    down_lq = p[8];
    down_snr = (int8_t)p[9];
  }
};

// ---------------------------------------------------------------- test state
Parser fromA, fromB;
LinkStats statsA, statsB;  // A: what the transmitter reports, B: what the receiver reports
uint16_t sent[16];
uint32_t changedAt = 0, stepNo = 0;
uint32_t rcSent = 0, rcBack = 0, checks = 0, matches = 0, mismatches = 0, passStreak = 0;
uint32_t lastFailures = 0, lastRcBack = 0;
bool passed = false;
uint16_t lastBad[5], lastWant[5];
uint8_t rxBufA[1024], rxBufB[1024];

uint16_t randomStick() { return (uint16_t)random(CRSF_MIN + 100, CRSF_MAX - 100); }

void newTargets(uint32_t now) {
  for (int i = 0; i < 4; i++) sent[i] = randomStick();
  sent[4] = (stepNo / 4) % 2 ? CRSF_MAX : CRSF_MIN;  // AUX1 (arm switch) flips every 2 s
  stepNo++;
  changedAt = now;
}

void checkRc(const uint16_t got[16], uint32_t now) {
  rcBack++;
  if (now - changedAt < SETTLE_MS) return;  // still on its way
  checks++;
  bool ok = true;
  for (int i = 0; i < 4; i++)
    if (abs((int)got[i] - (int)sent[i]) > TOLERANCE) ok = false;
  bool auxHigh = got[4] > CRSF_MID, wantHigh = sent[4] > CRSF_MID;
  if (auxHigh != wantHigh) ok = false;
  if (ok) {
    matches++;
  } else {
    mismatches++;
    for (int i = 0; i < 5; i++) {
      lastBad[i] = got[i];
      lastWant[i] = sent[i];
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(LED, OUTPUT);
  TX_PORT.addMemoryForRead(rxBufA, sizeof rxBufA);
  RX_PORT.addMemoryForRead(rxBufB, sizeof rxBufB);
  TX_PORT.begin(TX_BAUD);
  RX_PORT.begin(RX_BAUD);
  randomSeed(analogRead(A0) ^ micros());
  for (int i = 0; i < 16; i++) sent[i] = CRSF_MID;
  newTargets(millis());
  delay(1500);  // time to open the serial monitor
  Serial.println("\nELRS loopback: Teensy -> XR1 A (TX, pins 16/17) ~~air~~ XR1 B (RX, pins 0/1) -> Teensy");
  Serial.println("Power both XR1s with antennas on. A's LED goes solid when it sees this Teensy and links to B.");
}

void printStatus(uint32_t secs) {
  Serial.printf("[%3lus] A: %lu RC sent, %lu bytes back", secs, rcSent, fromA.bytes);
  if (statsA.seen) Serial.printf(" (telemetry LQ %d%%, %d dBm)", statsA.down_lq, statsA.down_rssi);
  Serial.printf(" | B: %lu bytes, %lu RC", fromB.bytes, rcBack);
  if (statsB.seen) Serial.printf(", LQ %d%%, RSSI %d/%d dBm, SNR %d", statsB.up_lq, statsB.up_rssi1, statsB.up_rssi2, statsB.up_snr);
  Serial.printf(" | sticks %lu/%lu match", matches, checks);
  if (fromA.badCrc + fromB.badCrc) Serial.printf(" | bad CRC A %lu B %lu", fromA.badCrc, fromB.badCrc);
  Serial.println();

  if (secs >= 3 && fromA.bytes == 0)
    Serial.println("   -> A says nothing: check A RX <- pin 17, A TX -> pin 16, 5V/GND, and that A was flashed as TX (full duplex).");
  if (secs >= 5 && fromB.bytes == 0)
    Serial.println("   -> B says nothing: normal until it links (B LED slow blink = no link). If it never links: same ELRS version"
                   " and binding phrase on both? Still nothing once linked: check B TX -> pin 0.");
  if (mismatches) {
    Serial.printf("   -> MISMATCH (last): sent %u %u %u %u aux %u, got %u %u %u %u aux %u\n", lastWant[0], lastWant[1],
                  lastWant[2], lastWant[3], lastWant[4], lastBad[0], lastBad[1], lastBad[2], lastBad[3], lastBad[4]);
    mismatches = 0;
  }
}

void loop() {
  static elapsedMicros sinceRc;
  static elapsedMillis sincePrint;
  static uint32_t secs = 0;
  uint32_t now = millis();

  if (now - changedAt >= STEP_MS) newTargets(now);
  if (sinceRc >= RC_PERIOD_US) {
    sinceRc -= RC_PERIOD_US;
    sendRc(sent);
    rcSent++;
  }

  while (TX_PORT.available())
    if (fromA.feed(TX_PORT.read()) && fromA.type() == TYPE_LINK_STATS) statsA.read(fromA.payload());

  while (RX_PORT.available()) {
    if (!fromB.feed(RX_PORT.read())) continue;
    if (fromB.type() == TYPE_RC) {
      uint16_t got[16];
      unpackChannels(fromB.payload(), got);
      checkRc(got, now);
    } else if (fromB.type() == TYPE_LINK_STATS) {
      statsB.read(fromB.payload());
    }
  }

  if (sincePrint >= 1000) {
    sincePrint -= 1000;
    secs++;
    printStatus(secs);
    // PASS after 10 s in a row with sticks arriving and every check matching.
    uint32_t failures = checks - matches;
    bool cleanSecond = rcBack > lastRcBack && failures == lastFailures;
    lastFailures = failures;
    lastRcBack = rcBack;
    passStreak = cleanSecond ? passStreak + 1 : 0;
    if (passStreak == 10 && !passed) {
      passed = true;
      Serial.printf("PASS: link up for 10 s, %lu/%lu stick checks matched, LQ %d%%, telemetry LQ %d%%.\n", matches, checks,
                    statsB.up_lq, statsA.down_lq);
    }
  }
  // LED: fast blink after PASS, slow blink before.
  digitalWrite(LED, (now / (passed ? 100 : 500)) % 2);
}
