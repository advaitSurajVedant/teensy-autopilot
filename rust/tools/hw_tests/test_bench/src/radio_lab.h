// Radio lab core, shared by tools/hw_tests/radio_lab (radio only) and
// tools/hw_tests/test_bench (radio + every sensor + SD card).
// The Teensy plays BOTH ends of an ExpressLRS link, driven from the PC.
//
//   PC (tools/test_bench.py, keyboard = RadioMaster Pocket)
//     |  USB serial: "rc 1500 1500 988 ..."   "up hello"   "down hi"   "ping"
//   Teensy as HANDSET ---CRSF 400k---> XR1 A (flashed RX-as-TX) ~~~ 2.4 GHz ~~~ XR1 B (receiver)
//   Teensy as FLIGHT CONTROLLER <---CRSF 420k--- XR1 B
//
// Uplink  (handset -> drone): sticks/switches as RC channels, plus text frames.
//         ELRS forwards CRSF extended frames addressed to the flight controller
//         (0xC8) over the air; the receiver outputs them to the FC unchanged.
// Downlink (drone -> handset): the FC side sends telemetry frames to B, B sends
//         them over the air in its telemetry slots, A outputs them to the handset.
//         Used for text replies and a flight-mode string (like a real FC shows
//         on the radio's screen).
//
// Both ends share this Teensy's clock, so every message carries its send time
// and one-way latencies are exact.
//
// The flight-controller side has no arming logic here. The handset screen shows
// fcMode, which the test bench's controller (pipeline.h) sets to MANUAL /
// STABILIZE / FAILSAFE; the radio-only firmware shows "RADIO LAB".
//
// Commands understood on the flight-controller side when they arrive over the air:
//   led on | led off | led blink    (the Teensy's orange LED: visible proof)
//   echo <text>                     replies with the text
//   status                          replies with state, LQ and RSSI
//
// Wiring (tools/hw_tests/elrs_loopback/README.md):
//   A RX <- pin 17 (TX4), A TX -> pin 16 (RX4)     B RX <- pin 1 (TX1), B TX -> pin 0 (RX1)
//   XR1 5 V / GND from the bench supply, its GND joined to the Teensy GND.

#pragma once
#include <Arduino.h>

namespace rl {

static auto &A_PORT = Serial4;         // XR1 A: transmitter module (RX flashed as TX)
static auto &B_PORT = Serial1;         // XR1 B: receiver
static const uint32_t A_BAUD = 400000;
static const uint32_t B_BAUD = 420000;
static const uint32_t RC_PERIOD_US = 4000;   // 250 Hz, like a handset
static const uint32_t PC_TIMEOUT_MS = 500;   // no "rc" from the PC -> safe values
static const int LED = 13;

// ------------------------------------------------------------------ CRSF
static const uint8_t ADDR_FC = 0xC8, ADDR_HANDSET = 0xEA, ADDR_TX_MODULE = 0xEE, ADDR_RX = 0xEC;
static const uint8_t T_LINK = 0x14, T_RC = 0x16, T_FLIGHT_MODE = 0x21, T_LAB = 0x7F;  // 0x7F: this lab's text frames
static const uint8_t K_TEXT = 'T', K_PING = 'P', K_PONG = 'Q', K_REPLY = 'R';
static const int MAX_TEXT = 48;

static uint8_t crc8(const uint8_t *p, size_t n) {
  uint8_t crc = 0;
  while (n--) {
    crc ^= *p++;
    for (int i = 0; i < 8; i++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xD5) : (uint8_t)(crc << 1);
  }
  return crc;
}

static uint16_t usToCrsf(int us) {
  long v = lround((us - 1500) * 1.6 + 992);
  return (uint16_t)constrain(v, 172, 1811);
}
static int crsfToUs(uint16_t c) { return (int)lround((c - 992) * 0.625 + 1500); }

static void packChannels(const uint16_t ch[16], uint8_t out[22]) {
  memset(out, 0, 22);
  uint32_t bit = 0;
  for (int i = 0; i < 16; i++)
    for (int b = 0; b < 11; b++, bit++)
      if (ch[i] & (1u << b)) out[bit / 8] |= (uint8_t)(1u << (bit % 8));
}

static void unpackChannels(const uint8_t in[22], uint16_t ch[16]) {
  uint32_t bit = 0;
  for (int i = 0; i < 16; i++) {
    ch[i] = 0;
    for (int b = 0; b < 11; b++, bit++)
      if (in[bit / 8] & (1u << (bit % 8))) ch[i] |= (uint16_t)(1u << b);
  }
}

struct Parser {
  uint8_t buf[66];
  uint8_t n = 0;
  uint32_t bytes = 0, frames = 0, badCrc = 0;
  bool feed(uint8_t b) {
    bytes++;
    if (n == 0) {
      if (b == ADDR_FC || b == ADDR_HANDSET || b == ADDR_TX_MODULE || b == ADDR_RX) buf[n++] = b;
      return false;
    }
    if (n == 1 && (b < 2 || b > 62)) {
      n = 0;
      return false;
    }
    buf[n++] = b;
    if (n < (uint8_t)(buf[1] + 2)) return false;
    n = 0;
    if (crc8(buf + 2, buf[1] - 1) != buf[buf[1] + 1]) {
      badCrc++;
      return false;
    }
    frames++;
    return true;
  }
  uint8_t type() const { return buf[2]; }
  uint8_t len() const { return buf[1] - 2; }  // payload bytes (without type and crc)
  const uint8_t *payload() const { return buf + 3; }
};

// RSSI bytes: ELRS sends uplink RSSI as a positive magnitude (60 = -60 dBm) but the
// TX module's downlink RSSI as a raw negative int8 (250 = -6 dBm). Accept both.
static int rssiDbm(uint8_t raw) { return raw >= 128 ? (int)raw - 256 : -(int)raw; }

struct LinkStats {
  uint32_t at = 0;
  int upRssi1 = 0, upRssi2 = 0, upLq = 0, upSnr = 0, antenna = 0, rfMode = 0, txPower = 0;
  int downRssi = 0, downLq = 0, downSnr = 0;
  void read(const uint8_t *p) {
    at = millis();
    upRssi1 = rssiDbm(p[0]);
    upRssi2 = rssiDbm(p[1]);
    upLq = p[2];
    upSnr = (int8_t)p[3];
    antenna = p[4];
    rfMode = p[5];
    txPower = p[6];
    downRssi = rssiDbm(p[7]);
    downLq = p[8];
    downSnr = (int8_t)p[9];
  }
};

// ------------------------------------------------------------------ state
static Parser fromA, fromB;
static LinkStats statsA, statsB;  // A: as seen by the transmitter, B: by the receiver
static uint8_t rxBufA[2048], rxBufB[2048], txBufA[512], txBufB[512];

static int pcUs[16];                  // latest values from the PC
static uint32_t pcAt = 0;             // when the PC last sent "rc"
static bool txOn = true;              // send RC to A at all
static bool failsafe = true;          // using safe values (PC silent)
static uint32_t rcSent = 0;

static int bUs[16];                   // channels B delivered
static uint32_t bAt = 0, bFrames = 0;

static uint8_t upSeq = 0, downSeq = 0, pingSeq = 0;

// Frames queued for each port (sent between RC frames / right away to B).
struct Queue {
  uint8_t data[8][64];
  uint8_t len[8];
  uint8_t head = 0, count = 0;
  bool push(const uint8_t *f, uint8_t n) {
    if (count == 8) return false;
    uint8_t i = (head + count) % 8;
    memcpy(data[i], f, n);
    len[i] = n;
    count++;
    return true;
  }
  bool pop(uint8_t *f, uint8_t &n) {
    if (!count) return false;
    memcpy(f, data[head], len[head]);
    n = len[head];
    head = (head + 1) % 8;
    count--;
    return true;
  }
};
static Queue toA;

// [addr, len, T_LAB, dest, orig, kind, seq, t0 (4), extra (4), text..., crc]
static uint8_t buildLab(uint8_t *f, uint8_t addr, uint8_t dest, uint8_t orig, uint8_t kind, uint8_t seq, uint32_t t0,
                        uint32_t extra, const char *text) {
  int n = text ? min((int)strlen(text), MAX_TEXT) : 0;
  f[0] = addr;
  f[2] = T_LAB;
  f[3] = dest;
  f[4] = orig;
  f[5] = kind;
  f[6] = seq;
  memcpy(f + 7, &t0, 4);
  memcpy(f + 11, &extra, 4);
  if (n) memcpy(f + 15, text, n);
  uint8_t payloadPlusType = 1 + 12 + n;  // type + dest/orig/kind/seq/t0/extra + text
  f[1] = payloadPlusType + 1;             // + crc
  f[15 + n] = crc8(f + 2, payloadPlusType);
  return 16 + n;
}

static void sendUp(uint8_t kind, uint8_t seq, uint32_t t0, uint32_t extra, const char *text) {
  uint8_t f[64];
  uint8_t n = buildLab(f, ADDR_TX_MODULE, ADDR_FC, ADDR_HANDSET, kind, seq, t0, extra, text);
  if (!toA.push(f, n)) Serial.println("#warn,uplink queue full");
}

static void sendDown(uint8_t kind, uint8_t seq, uint32_t t0, uint32_t extra, const char *text) {
  uint8_t f[64];
  uint8_t n = buildLab(f, ADDR_FC, ADDR_HANDSET, ADDR_FC, kind, seq, t0, extra, text);
  B_PORT.write(f, n);
}

static void sendFlightMode(const char *text) {
  uint8_t f[32];
  int n = min((int)strlen(text), 15);
  f[0] = ADDR_FC;
  f[1] = n + 1 + 2;  // text + NUL + type + crc
  f[2] = T_FLIGHT_MODE;
  memcpy(f + 3, text, n);
  f[3 + n] = 0;
  f[4 + n] = crc8(f + 2, n + 2);
  B_PORT.write(f, n + 5);
}

static void sendRc() {
  uint16_t ch[16];
  bool usePc = millis() - pcAt < PC_TIMEOUT_MS;
  if (usePc != !failsafe) {
    failsafe = !usePc;
    Serial.printf("#failsafe,%d\n", failsafe ? 1 : 0);
  }
  for (int i = 0; i < 16; i++) {
    int safe = (i == 0 || i == 1 || i == 3) ? 1500 : 988;  // sticks centred, throttle + switches low
    ch[i] = usToCrsf(usePc ? pcUs[i] : safe);
  }
  uint8_t f[26] = {ADDR_TX_MODULE, 24, T_RC};
  packChannels(ch, f + 3);
  f[25] = crc8(f + 2, 23);
  A_PORT.write(f, sizeof f);
  rcSent++;
}

// ------------------------------------------------------------------ flight mode on the handset
// Whatever is flying sets fcMode (the test bench's controller writes MANUAL / STABILIZE /
// FAILSAFE here); it is shown on the handset screen through the ELRS flight-mode frame.
static const char *fcMode = "RADIO LAB";
static char ledMode = '0';       // '0' off, '1' on, 'b' blink

static void fcUpdate() {
  // On change, else once a second: ELRS downlink is slow (a few dozen bytes/s at
  // the default telemetry ratio) and the receiver keeps only the newest flight mode.
  static uint32_t lastSent = 0;
  static char lastText[20] = "";
  if (strcmp(fcMode, lastText) || millis() - lastSent > 1000) {
    snprintf(lastText, sizeof lastText, "%s", fcMode);
    lastSent = millis();
    sendFlightMode(fcMode);
  }
}

// A text arrived at the FC over the air: act on it like a tiny command line.
static void fcCommand(const char *text, uint8_t seq) {
  char reply[MAX_TEXT + 1];
  reply[0] = 0;
  if (!strcmp(text, "led on")) {
    ledMode = '1';
    snprintf(reply, sizeof reply, "led is on");
  } else if (!strcmp(text, "led off")) {
    ledMode = '0';
    snprintf(reply, sizeof reply, "led is off");
  } else if (!strcmp(text, "led blink")) {
    ledMode = 'b';
    snprintf(reply, sizeof reply, "led is blinking");
  } else if (!strncmp(text, "echo ", 5)) {
    snprintf(reply, sizeof reply, "%s", text + 5);
  } else if (!strcmp(text, "status")) {
    snprintf(reply, sizeof reply, "%s LQ%d %ddBm thr%d", fcMode, statsB.upLq, statsB.upRssi1, bUs[2]);
  }
  if (reply[0]) sendDown(K_REPLY, seq, millis(), 0, reply);
}

// ------------------------------------------------------------------ frames from the radios
static void labFrame(char side, const uint8_t *p, uint8_t len) {
  if (len < 12) return;
  uint8_t kind = p[2], seq = p[3];
  uint32_t t0, extra;
  memcpy(&t0, p + 4, 4);
  memcpy(&extra, p + 8, 4);
  char text[MAX_TEXT + 1];
  int n = min((int)len - 12, MAX_TEXT);
  memcpy(text, p + 12, n);
  text[n] = 0;
  uint32_t now = millis();
  if (side == 'B') {  // arrived at the receiver = uplink delivered
    if (kind == K_PING) {
      Serial.printf("#ping_up,%u,%lu\n", seq, (unsigned long)(now - t0));
      sendDown(K_PONG, seq, t0, now, nullptr);  // extra = when it reached the FC
    } else {
      Serial.printf("#msg,up,%u,%lu,%s\n", seq, (unsigned long)(now - t0), text);
      fcCommand(text, seq);
    }
  } else {  // arrived at the transmitter = downlink delivered
    if (kind == K_PONG) {
      Serial.printf("#ping,%u,%lu,%lu,%lu\n", seq, (unsigned long)(extra - t0), (unsigned long)(now - extra),
                    (unsigned long)(now - t0));
    } else if (kind == K_REPLY) {
      Serial.printf("#msg,reply,%u,%lu,%s\n", seq, (unsigned long)(now - t0), text);
    } else {
      Serial.printf("#msg,down,%u,%lu,%s\n", seq, (unsigned long)(now - t0), text);
    }
  }
}

static void readA() {
  while (A_PORT.available()) {
    if (!fromA.feed(A_PORT.read())) continue;
    const uint8_t *p = fromA.payload();
    switch (fromA.type()) {
      case T_LINK:
        if (fromA.len() >= 10) statsA.read(p);
        break;
      case T_FLIGHT_MODE: {
        static char last[20] = "";
        static uint32_t lastPrint = 0;
        char fm[20];
        int n = min((int)fromA.len(), 19);
        memcpy(fm, p, n);
        fm[n] = 0;
        if (strcmp(fm, last) || millis() - lastPrint > 1000) {
          Serial.printf("#fm,%s\n", fm);
          strcpy(last, fm);
          lastPrint = millis();
        }
        break;
      }
      case T_LAB:
        if (p[1] == ADDR_FC) labFrame('A', p, fromA.len());
        break;
      default: {
        static uint32_t lastOther = 0;
        if (millis() - lastOther > 2000) {
          Serial.printf("#other,A,0x%02X,%u\n", fromA.type(), fromA.len());
          lastOther = millis();
        }
      }
    }
  }
}

static void readB() {
  while (B_PORT.available()) {
    if (!fromB.feed(B_PORT.read())) continue;
    const uint8_t *p = fromB.payload();
    switch (fromB.type()) {
      case T_RC: {
        uint16_t ch[16];
        unpackChannels(p, ch);
        for (int i = 0; i < 16; i++) bUs[i] = crsfToUs(ch[i]);
        bAt = millis();
        bFrames++;
        break;
      }
      case T_LINK:
        if (fromB.len() >= 10) statsB.read(p);
        break;
      case T_LAB:
        if (p[1] == ADDR_HANDSET) labFrame('B', p, fromB.len());
        break;
      default: {
        static uint32_t lastOther = 0;
        if (millis() - lastOther > 2000) {
          Serial.printf("#other,B,0x%02X,%u\n", fromB.type(), fromB.len());
          lastOther = millis();
        }
      }
    }
  }
}

// ------------------------------------------------------------------ PC commands
// Returns true when the line was a radio lab command.
inline bool handleLine(char *line) {
  if (!strncmp(line, "rc ", 3)) {
    char *s = line + 3;
    for (int i = 0; i < 16; i++) {
      char *end;
      long v = strtol(s, &end, 10);
      if (end == s) break;
      pcUs[i] = constrain((int)v, 800, 2200);
      s = end;
    }
    pcAt = millis();
  } else if (!strncmp(line, "up ", 3)) {
    uint8_t seq = ++upSeq;
    sendUp(K_TEXT, seq, millis(), 0, line + 3);
    Serial.printf("#sent,up,%u,%s\n", seq, line + 3);
  } else if (!strncmp(line, "down ", 5)) {
    uint8_t seq = ++downSeq;
    sendDown(K_TEXT, seq, millis(), 0, line + 5);
    Serial.printf("#sent,down,%u,%s\n", seq, line + 5);
  } else if (!strcmp(line, "ping")) {
    uint8_t seq = ++pingSeq;
    sendUp(K_PING, seq, millis(), 0, nullptr);
    Serial.printf("#sent,ping,%u\n", seq);
  } else if (!strcmp(line, "tx on")) {
    txOn = true;
    Serial.println("#tx,1");
  } else if (!strcmp(line, "tx off")) {
    txOn = false;
    Serial.println("#tx,0");
  } else {
    return false;
  }
  return true;
}

// ------------------------------------------------------------------ reports
static void report() {
  static uint32_t lastRx = 0, lastLink = 0;
  uint32_t now = millis();
  if (now - lastRx >= 50) {  // 20 Hz: what the receiver delivered
    lastRx = now;
    Serial.printf("#rx,%ld", bAt ? (long)(now - bAt) : -1L);
    for (int i = 0; i < 12; i++) Serial.printf(",%d", bAt ? bUs[i] : 0);
    Serial.println();
  }
  if (now - lastLink >= 500) {  // 2 Hz: link quality and counters
    lastLink = now;
    // receiver's view (uplink) | transmitter's view (downlink) | counters
    Serial.printf("#link,%ld,%d,%d,%d,%d,%d,%d,%ld,%d,%d,%d,%lu,%lu,%lu,%lu,%lu,%lu,%d,%d\n",
                  statsB.at ? (long)(now - statsB.at) : -1L, statsB.upLq, statsB.upRssi1, statsB.upRssi2, statsB.upSnr,
                  statsB.rfMode, statsB.txPower, statsA.at ? (long)(now - statsA.at) : -1L, statsA.downLq,
                  statsA.downRssi, statsA.downSnr, (unsigned long)rcSent, (unsigned long)bFrames,
                  (unsigned long)fromA.bytes, (unsigned long)fromB.bytes, (unsigned long)fromA.badCrc,
                  (unsigned long)fromB.badCrc, txOn ? 1 : 0, failsafe ? 1 : 0);
  }
}


// Call once from setup().
inline void begin() {
  pinMode(LED, OUTPUT);
  A_PORT.addMemoryForRead(rxBufA, sizeof rxBufA);
  B_PORT.addMemoryForRead(rxBufB, sizeof rxBufB);
  A_PORT.addMemoryForWrite(txBufA, sizeof txBufA);
  B_PORT.addMemoryForWrite(txBufB, sizeof txBufB);
  A_PORT.begin(A_BAUD);
  B_PORT.begin(B_BAUD);
  for (int i = 0; i < 16; i++) pcUs[i] = bUs[i] = 1500;
}

// Call as often as possible from loop() (RC goes out every 4 ms).
inline void poll() {
  static elapsedMicros sinceRc;
  if (sinceRc >= RC_PERIOD_US) {
    sinceRc -= RC_PERIOD_US;
    if (sinceRc > RC_PERIOD_US) sinceRc = 0;  // don't burst after a stall
    if (txOn) {
      sendRc();
      uint8_t f[64], n;
      if (toA.pop(f, n)) A_PORT.write(f, n);  // at most one text frame per RC frame
    }
  }
  readA();
  readB();
  fcUpdate();
  report();
  uint32_t now = millis();
  digitalWrite(LED, ledMode == '1' || (ledMode == 'b' && (now / 150) % 2));
}
}  // namespace rl
