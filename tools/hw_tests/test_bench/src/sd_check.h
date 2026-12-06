// SD card check, shared by tools/hw_tests/sd_check and tools/hw_tests/test_bench.
// SD card check for the Teensy 4.1 built-in slot. Independent of the Rust
// firmware: if this passes, the card, the slot and the wiring inside the
// Teensy are fine.
//
// What it does (automatically after boot, again when you press Enter):
//   1. SDIO (the fast 4-bit mode the C++ SD library uses): card type, size,
//      maker, filesystem (FAT16 / FAT32 / exFAT), what's in the root folder.
//   2. Writes 1 MiB into its own folder /TEENSYCK, reads it back, checks every
//      byte, measures speed, then deletes the file and the folder again.
//      Nothing else on the card is touched (your EdgeTX files stay as they are).
//   3. If SDIO fails: tries the card in SPI mode on the same pins (the mode the
//      Rust logger uses) to tell "card missing" from "card stuck in SPI mode".
//
// Card stuck in SPI mode: once any SPI-mode firmware (the Rust logger) has
// talked to a card, the card stays in SPI mode until it loses power. Then SDIO
// fails but SPI works. Fix: unplug the Teensy USB AND switch off the bench
// supply for 5 s (the XR1s can keep the Teensy half-powered through the UART
// pins), then try again.
//
// Output: plain lines for people, plus "#sdcheck,..." lines for tools.
// Commands: Enter = run again, s = SPI-mode probe only.

#pragma once
#include <Arduino.h>
#include <SdFat.h>

namespace sdc {
static SdFs sd;
static const char *TEST_DIR = "/TEENSYCK";
static const char *TEST_FILE = "/TEENSYCK/TEST.BIN";
static const uint32_t TEST_BYTES = 1024 * 1024;

// ------------------------------------------------------------------ helpers
static const char *fatName(uint8_t t) {
  switch (t) {
    case 12: return "FAT12";
    case 16: return "FAT16";
    case 32: return "FAT32";
    case 64: return "exFAT";
    default: return "unknown";
  }
}

static const char *cardTypeName(uint8_t t) {
  switch (t) {
    case SD_CARD_TYPE_SD1: return "SD1 (<=2 GB)";
    case SD_CARD_TYPE_SD2: return "SD2 (<=2 GB)";
    case SD_CARD_TYPE_SDHC: return "SDHC/SDXC";
    default: return "unknown";
  }
}

static uint8_t pattern(uint32_t i) { return (uint8_t)(i * 31u + 7u); }

// ------------------------------------------------------------------ SDIO test
// Returns true when everything passed.
inline bool sdioCheck() {
  Serial.println("\n=== 1. SDIO (C++ SD library) ===");
  bool mounted = sd.begin(SdioConfig(FIFO_SDIO));
  SdCard *card = sd.card();
  if (!mounted) {
    uint8_t code = card ? card->errorCode() : 0;
    uint32_t data = card ? card->errorData() : 0;
    if (code == 0) {
      // Card started but no filesystem could be mounted.
      Serial.println("Card answered, but no FAT16/FAT32/exFAT filesystem found on it.");
      Serial.printf("#sdcheck,sdio,card_ok_no_filesystem,sectors=%lu\n", card ? (unsigned long)card->sectorCount() : 0ul);
      return false;
    }
    Serial.print("Card did not start in SDIO mode: error ");
    printSdErrorSymbol(&Serial, code);
    Serial.print(" (");
    printSdErrorText(&Serial, code);
    Serial.printf("), data 0x%lX\n", (unsigned long)data);
    Serial.printf("#sdcheck,sdio,init_failed,code=%u,data=%lu\n", code, (unsigned long)data);
    return false;
  }

  uint32_t sectors = card->sectorCount();
  double gb = sectors * 512.0 / 1e9;
  cid_t cid;
  bool haveCid = card->readCID(&cid);
  Serial.printf("Card: %s, %.2f GB (%lu sectors)\n", cardTypeName(card->type()), gb, (unsigned long)sectors);
  if (haveCid) {
    Serial.printf("Maker id 0x%02X, product '%.5s', made %u/%u\n", cid.mid, cid.pnm, cid.mdt_month,
                  2000 + cid.mdt_year_low + 10 * cid.mdt_year_high);
  }
  uint8_t fat = sd.fatType();
  uint64_t total = (uint64_t)sd.clusterCount() * sd.bytesPerCluster();
  Serial.printf("Filesystem: %s, %.2f GB, cluster %lu bytes\n", fatName(fat), total / 1e9,
                (unsigned long)sd.bytesPerCluster());
  if (fat == 64) {
    Serial.println("NOTE: exFAT. The C++ library reads it, but the Rust logger (embedded-sdmmc) only");
    Serial.println("      supports FAT16/FAT32. Use a FAT32 card for the Rust firmware.");
  }
  Serial.printf("#sdcheck,sdio,mounted,type=%u,mb=%lu,fs=%s\n", card->type(), (unsigned long)(sectors / 2048), fatName(fat));

  // Root listing (proves we read real data, e.g. EdgeTX's RADIO/MODELS/SOUNDS folders).
  Serial.println("Root folder:");
  FsFile root = sd.open("/");
  FsFile entry;
  int shown = 0;
  char name[64];
  while (entry.openNext(&root, O_RDONLY)) {
    entry.getName(name, sizeof name);
    if (shown < 30) {
      if (entry.isDir()) Serial.printf("  [dir]  %s\n", name);
      else Serial.printf("  %7lu KB  %s\n", (unsigned long)(entry.fileSize() / 1024), name);
    }
    shown++;
    entry.close();
  }
  root.close();
  if (shown > 30) Serial.printf("  ... and %d more\n", shown - 30);
  if (shown == 0) Serial.println("  (empty)");
  Serial.printf("#sdcheck,sdio,root_entries=%d\n", shown);

  // Write / read / verify in our own folder only.
  bool madeDir = false;
  if (!sd.exists(TEST_DIR)) {
    if (!sd.mkdir(TEST_DIR)) {
      Serial.println("FAIL: could not create /TEENSYCK (card write-protected or full?)");
      Serial.println("#sdcheck,sdio,FAIL,mkdir");
      return false;
    }
    madeDir = true;
  }
  static uint8_t buf[4096];
  FsFile f = sd.open(TEST_FILE, O_WRONLY | O_CREAT | O_TRUNC);
  bool ok = (bool)f;
  uint32_t t0 = micros();
  for (uint32_t done = 0; ok && done < TEST_BYTES; done += sizeof buf) {
    for (uint32_t i = 0; i < sizeof buf; i++) buf[i] = pattern(done + i);
    ok = f.write(buf, sizeof buf) == sizeof buf;
  }
  if (f) ok &= f.close();
  uint32_t writeUs = micros() - t0;

  uint32_t badAt = 0xFFFFFFFF;
  f = sd.open(TEST_FILE, O_RDONLY);
  bool readOk = ok && (bool)f;
  t0 = micros();
  for (uint32_t done = 0; readOk && done < TEST_BYTES; done += sizeof buf) {
    readOk = f.read(buf, sizeof buf) == (int)sizeof buf;
    for (uint32_t i = 0; readOk && i < sizeof buf; i++) {
      if (buf[i] != pattern(done + i)) {
        badAt = done + i;
        readOk = false;
      }
    }
  }
  if (f) f.close();
  uint32_t readUs = micros() - t0;
  sd.remove(TEST_FILE);
  if (madeDir) sd.rmdir(TEST_DIR);

  float wKBs = TEST_BYTES / 1024.0f / (writeUs / 1e6f);
  float rKBs = TEST_BYTES / 1024.0f / (readUs / 1e6f);
  if (!ok) {
    Serial.println("FAIL: writing the 1 MiB test file failed.");
    Serial.println("#sdcheck,sdio,FAIL,write");
    return false;
  }
  if (!readOk) {
    if (badAt != 0xFFFFFFFF) Serial.printf("FAIL: read back wrong data at byte %lu\n", (unsigned long)badAt);
    else Serial.println("FAIL: reading the test file back failed.");
    Serial.println("#sdcheck,sdio,FAIL,read");
    return false;
  }
  Serial.printf("Write %.0f KB/s, read %.0f KB/s, 1 MiB verified, test file and folder removed.\n", wKBs, rKBs);
  Serial.printf("#sdcheck,sdio,PASS,write_kBps=%.0f,read_kBps=%.0f\n", wKBs, rKBs);
  return true;
}

// ------------------------------------------------------------------ SPI probe
// Same pins and mode as the Rust logger: CS=DAT3 (46), MOSI=CMD (45),
// SCK=CLK (44), MISO=DAT0 (43). DAT1 (42) / DAT2 (47) just pulled up.
static const int P_CS = 46, P_MOSI = 45, P_SCK = 44, P_MISO = 43, P_DAT1 = 42, P_DAT2 = 47;
static uint32_t spiReplies = 0;

static uint8_t spiByte(uint8_t out) {
  uint8_t in = 0;
  for (int bit = 7; bit >= 0; bit--) {
    digitalWriteFast(P_MOSI, (out >> bit) & 1);
    delayNanoseconds(1250);
    digitalWriteFast(P_SCK, HIGH);
    delayNanoseconds(1250);  // ~400 kHz; sample at the end of the high phase
    in = (uint8_t)((in << 1) | digitalReadFast(P_MISO));
    digitalWriteFast(P_SCK, LOW);
  }
  if (in != 0xFF) spiReplies++;
  return in;
}

// Sends a command, returns R1 (0xFF = no answer). CS stays low throughout.
static uint8_t spiCommand(uint8_t cmd, uint32_t arg, uint8_t crc) {
  spiByte(0xFF);
  spiByte(0x40 | cmd);
  spiByte(arg >> 24);
  spiByte(arg >> 16);
  spiByte(arg >> 8);
  spiByte(arg);
  spiByte(crc);
  for (int i = 0; i < 10; i++) {
    uint8_t r = spiByte(0xFF);
    if (!(r & 0x80)) return r;
  }
  return 0xFF;
}

// Returns true when the card answers and finishes starting up in SPI mode.
inline bool spiProbe() {
  Serial.println("\n=== 2. SPI mode probe (what the Rust logger uses) ===");
  spiReplies = 0;
  pinMode(P_CS, OUTPUT);
  pinMode(P_MOSI, OUTPUT);
  pinMode(P_SCK, OUTPUT);
  pinMode(P_MISO, INPUT_PULLUP);
  pinMode(P_DAT1, INPUT_PULLUP);
  pinMode(P_DAT2, INPUT_PULLUP);
  digitalWriteFast(P_CS, HIGH);
  digitalWriteFast(P_MOSI, HIGH);
  digitalWriteFast(P_SCK, LOW);
  delay(2);
  for (int i = 0; i < 10; i++) spiByte(0xFF);  // 80 clocks with CS high
  digitalWriteFast(P_CS, LOW);

  uint8_t r0 = 0xFF;
  for (int attempt = 0; attempt < 20 && r0 != 0x01; attempt++) r0 = spiCommand(0, 0, 0x95);
  Serial.printf("CMD0 (reset): R1=0x%02X %s\n", r0, r0 == 0x01 ? "(idle, good)" : r0 == 0xFF ? "(no answer)" : "");
  if (r0 != 0x01) {
    digitalWriteFast(P_CS, HIGH);
    Serial.printf("#sdcheck,spi,no_answer,replies=%lu\n", (unsigned long)spiReplies);
    return false;
  }
  uint8_t r8 = spiCommand(8, 0x1AA, 0x87);
  uint8_t echo[4] = {0, 0, 0, 0};
  if (!(r8 & 0x04))
    for (int i = 0; i < 4; i++) echo[i] = spiByte(0xFF);
  Serial.printf("CMD8 (voltage check): R1=0x%02X echo=%02X %02X %02X %02X %s\n", r8, echo[0], echo[1], echo[2], echo[3],
                echo[3] == 0xAA ? "(SD v2 card, good)" : "");
  uint8_t r41 = 0xFF;
  uint32_t t0 = millis();
  while (millis() - t0 < 1500) {
    spiCommand(55, 0, 0x01);
    r41 = spiCommand(41, 0x40000000, 0x01);
    if (r41 == 0x00) break;
    delay(5);
  }
  Serial.printf("ACMD41 (start up): R1=0x%02X after %lu ms %s\n", r41, millis() - t0, r41 == 0 ? "(ready, good)" : "(did not finish)");
  uint8_t ocr[4] = {0, 0, 0, 0};
  uint8_t r58 = spiCommand(58, 0, 0x01);
  for (int i = 0; i < 4; i++) ocr[i] = spiByte(0xFF);
  Serial.printf("CMD58 (OCR): R1=0x%02X OCR=%02X%02X%02X%02X %s\n", r58, ocr[0], ocr[1], ocr[2], ocr[3],
                (ocr[0] & 0x40) ? "(high capacity)" : "");
  spiByte(0xFF);
  digitalWriteFast(P_CS, HIGH);
  bool ok = r41 == 0x00;
  Serial.printf("#sdcheck,spi,%s,cmd0=%u,acmd41=%u\n", ok ? "ready" : "not_ready", r0, r41);
  return ok;
}

// ------------------------------------------------------------------ main flow
static bool spiTouched = false;  // after an SPI probe, SDIO needs a power cycle
static bool waitingForCard = false;

inline void runAll(bool quiet) {
  if (!quiet) {
    Serial.println("\n############ Teensy 4.1 built-in SD slot check ############");
    if (spiTouched) Serial.println("(SPI probe already ran since power-up: SDIO will fail until the Teensy loses power.)");
  }
  waitingForCard = false;
  if (sdioCheck()) {
    Serial.println("\nRESULT: PASS. Card, slot and filesystem are fine.");
    Serial.println("#sdcheck,result,PASS");
    return;
  }
  sd.end();
  bool spi = spiProbe();
  spiTouched = true;
  Serial.println();
  if (spi) {
    Serial.println("RESULT: the card is there and answers in SPI mode (the Rust logger will be able to use it),");
    Serial.println("        but SDIO failed. Most likely the card is still in SPI mode from an earlier run.");
    Serial.println("        Unplug the Teensy USB and switch off the bench supply for 5 s, then run this again.");
    Serial.println("#sdcheck,result,SPI_ONLY");
  } else {
    Serial.println("RESULT: no answer in SDIO or SPI mode: the card is missing or not seated.");
    Serial.println("        Push it in with the label facing up (contacts toward the board) until it is flush");
    Serial.println("        with the slot edge (no click). Retrying every 3 s...");
    Serial.println("#sdcheck,result,NO_CARD");
    waitingForCard = true;
  }
}

}  // namespace sdc
