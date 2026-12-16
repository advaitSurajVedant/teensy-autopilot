// SD card lab for the test bench UI: card info, folder listing, write a line of
// text, read any file back, record sensor data to a CSV, delete our own files.
//
// Everything we create goes in /BENCH. The card came out of a RadioMaster Pocket,
// so EdgeTX's own files are only ever read, never written or deleted.
//
// Commands (USB serial, one per line):
//   sd info                 mount if needed; "#sd,info,ok,type=..,size_mb=..,fs=..,free_mb=.."
//   sd ls [/path]           "#sd,entry,<dir>,<size>,<d|f>,<name>" ... "#sd,ls,end,<dir>,<count>"
//   sd write NAME text...   append "text" + newline to /BENCH/NAME; "#sd,write,ok,<path>,<bytes>,<size>,<us>"
//   sd read /path           "#sd,read,begin,<path>,<size>,<text|binary>", then "#sd,data,<line>" for text
//                           (up to 256 KB) or "#sd,hex,<offset>,<hex>" for the first 512 bytes of a
//                           binary file, then "#sd,read,end,<path>,<bytes>,<ms>,<truncated 0|1>"
//   sd rm NAME              delete /BENCH/NAME
//   sd rec start|stop       record a sensor snapshot at 20 Hz to /BENCH/RECnnn.CSV; while recording
//                           "sdrec" data lines report lines, bytes and write times (2 Hz)
// Failures answer "#sd,<command>,fail,<reason>".
#pragma once
#include <Arduino.h>
#include <SdFat.h>

#include "radio_lab.h"
#include "sd_check.h"
#include "services/health_report.h"
#include "services/log_output.h"

namespace sdl {
using sdc::sd;

static const char *kDir = "/BENCH";
static const uint32_t kReadCap = 256 * 1024;
static bool mounted = false;

// ------------------------------------------------------------------ helpers
static void fail(const char *cmd, const char *why) { Serial.printf("#sd,%s,fail,%s\n", cmd, why); }

inline bool mount(const char *cmd) {
  if (mounted) return true;
  if (sdc::spiTouched) {
    fail(cmd, "card is in SPI mode since the last probe: unplug USB and switch the bench supply off for 5 s");
    return false;
  }
  mounted = sd.begin(SdioConfig(FIFO_SDIO));
  if (!mounted) {
    SdCard *card = sd.card();
    uint8_t code = card ? card->errorCode() : 0;
    sd.end();
    if (code) {
      char why[120];
      snprintf(why, sizeof why, "no answer (error 0x%02X): no card or not seated; after an SPI-mode "
               "firmware: power-cycle", code);
      fail(cmd, why);
    } else {
      fail(cmd, "card answers but has no FAT16/FAT32/exFAT filesystem");
    }
  }
  return mounted;
}

// Our own file names only: 1-12 chars of A-Z a-z 0-9 . _ -
static bool okName(const char *name) {
  size_t n = strlen(name);
  if (n == 0 || n > 12 || name[0] == '.') return false;
  for (size_t i = 0; i < n; i++) {
    char c = name[i];
    if (!(isalnum((unsigned char)c) || c == '.' || c == '_' || c == '-')) return false;
  }
  return true;
}

static bool ensureDir() { return sd.exists(kDir) || sd.mkdir(kDir); }

// ------------------------------------------------------------------ recorder
struct Recorder {
  FsFile file;
  bool on = false;
  char path[32] = "";
  uint32_t lines = 0, bytes = 0, maxWriteUs = 0, lastWriteUs = 0, errors = 0;
  uint32_t startMs = 0, lastSync = 0, lastReport = 0;
  char buf[2048];
  size_t used = 0;
};
static Recorder rec;

static void timed(uint32_t us) {
  rec.lastWriteUs = us;
  if (us > rec.maxWriteUs) rec.maxWriteUs = us;
}

static void flushBuf(bool sync) {
  if (rec.used) {
    uint32_t t0 = micros();
    size_t n = rec.file.write(rec.buf, rec.used);
    timed(micros() - t0);
    if (n == rec.used) rec.bytes += n;
    else rec.errors++;
    rec.used = 0;
  }
  if (sync) {
    uint32_t t0 = micros();
    if (!rec.file.sync()) rec.errors++;
    timed(micros() - t0);
    rec.lastSync = millis();
  }
}

inline bool recording() { return rec.on; }

// One CSV line (with its newline) from main.cpp, 20 times a second.
inline void record(const char *line) {
  if (!rec.on) return;
  size_t n = strlen(line);
  if (rec.used + n > sizeof rec.buf) flushBuf(false);
  if (n > sizeof rec.buf) return;
  memcpy(rec.buf + rec.used, line, n);
  rec.used += n;
  rec.lines++;
  if (rec.used >= 1024) flushBuf(false);                 // 2 sectors at a time
  if (millis() - rec.lastSync >= 2000) flushBuf(true);  // directory entry up to date every 2 s
}

static void report(ap::LogOutput &out) {
  ap::LogLine l("sdrec", millis());
  l.u(rec.on).u(rec.lines).u(rec.bytes + rec.used).u(rec.maxWriteUs).u(rec.lastWriteUs).u(rec.errors);
  out.write(l);
}

inline void schema(ap::LogOutput &out) {
  ap::write_schema(out, "sdrec", "on,lines,bytes,max_write_us,last_write_us,errors");
}

// From loop(): 2 Hz status while recording.
inline void poll(ap::LogOutput &out) {
  if (rec.on && millis() - rec.lastReport >= 500) {
    rec.lastReport = millis();
    report(out);
  }
}

static const char *kRecHeader =
    "t_ms,roll_deg,pitch_deg,yaw_deg,alt_m,pressure_pa,diff_pa,airspeed_mps,distance_mm,sats\n";

static void recStart(ap::LogOutput &out) {
  if (rec.on) {
    Serial.printf("#sd,rec,started,%s\n", rec.path);
    return;
  }
  if (!mount("rec")) return;
  if (!ensureDir()) return fail("rec", "could not create /BENCH (card full or write-protected?)");
  for (int i = 0; i < 1000; i++) {
    snprintf(rec.path, sizeof rec.path, "%s/REC%03d.CSV", kDir, i);
    if (!sd.exists(rec.path)) break;
  }
  rec.file = sd.open(rec.path, O_WRONLY | O_CREAT | O_TRUNC);
  if (!rec.file) {
    mounted = false;
    return fail("rec", "could not create the file");
  }
  rec.lines = rec.bytes = rec.maxWriteUs = rec.lastWriteUs = rec.errors = 0;
  rec.used = 0;
  rec.startMs = rec.lastSync = rec.lastReport = millis();
  rec.on = true;
  record(kRecHeader);
  rec.lines = 0;  // the header isn't a sample
  Serial.printf("#sd,rec,started,%s\n", rec.path);
  report(out);
}

static void recStop(ap::LogOutput &out) {
  if (!rec.on) {
    Serial.println("#sd,rec,stopped,none,0,0,0");
    return;
  }
  flushBuf(true);
  rec.file.close();
  rec.on = false;
  Serial.printf("#sd,rec,stopped,%s,%lu,%lu,%lu\n", rec.path, (unsigned long)rec.lines, (unsigned long)rec.bytes,
                (unsigned long)rec.maxWriteUs);
  report(out);
}

// ------------------------------------------------------------------ commands
static void cmdInfo() {
  if (!mount("info")) return;
  SdCard *card = sd.card();
  uint32_t sectors = card ? card->sectorCount() : 0;
  uint32_t t0 = millis();
  uint64_t cluster = sd.bytesPerCluster();
  uint64_t total = (uint64_t)sd.clusterCount() * cluster;
  int32_t freeClusters = sd.freeClusterCount();
  uint64_t freeBytes = freeClusters > 0 ? (uint64_t)freeClusters * cluster : 0;
  Serial.printf("#sd,info,ok,type=%s,size_mb=%lu,fs=%s,volume_mb=%lu,free_mb=%lu,cluster=%lu,scan_ms=%lu\n",
                card ? sdc::cardTypeName(card->type()) : "?", (unsigned long)(sectors / 2048),
                sdc::fatName(sd.fatType()), (unsigned long)(total >> 20), (unsigned long)(freeBytes >> 20),
                (unsigned long)cluster, (unsigned long)(millis() - t0));
}

static void cmdList(const char *dirPath) {
  if (!mount("ls")) return;
  FsFile dir = sd.open(dirPath, O_RDONLY);
  if (!dir || !dir.isDir()) {
    if (dir) dir.close();
    return fail("ls", "no such folder");
  }
  FsFile entry;
  char name[64];
  int count = 0;
  while (count < 300 && entry.openNext(&dir, O_RDONLY)) {
    entry.getName(name, sizeof name);
    Serial.printf("#sd,entry,%s,%lu,%c,%s\n", dirPath, (unsigned long)entry.fileSize(), entry.isDir() ? 'd' : 'f',
                  name);
    entry.close();
    count++;
  }
  dir.close();
  Serial.printf("#sd,ls,end,%s,%d\n", dirPath, count);
}

static void cmdWrite(char *args) {
  char *text = strchr(args, ' ');
  if (text) *text++ = 0;
  if (!okName(args)) return fail("write", "file name must be 1-12 letters/digits/._- (it goes in /BENCH)");
  if (!text) text = (char *)"";
  if (!mount("write")) return;
  if (!ensureDir()) return fail("write", "could not create /BENCH (card full or write-protected?)");
  char path[32];
  snprintf(path, sizeof path, "%s/%s", kDir, args);
  if (rec.on && !strcmp(path, rec.path)) return fail("write", "that file is being recorded");
  uint32_t t0 = micros();
  FsFile f = sd.open(path, O_WRONLY | O_CREAT | O_APPEND);
  if (!f) {
    mounted = false;
    return fail("write", "could not open the file");
  }
  size_t n = strlen(text);
  bool ok = f.write(text, n) == n && f.write("\n", 1) == 1;
  ok &= f.sync();
  uint32_t size = f.fileSize();
  f.close();
  uint32_t us = micros() - t0;
  if (!ok) {
    mounted = false;
    return fail("write", "write failed (card full or removed?)");
  }
  Serial.printf("#sd,write,ok,%s,%u,%lu,%lu\n", path, (unsigned)(n + 1), (unsigned long)size, (unsigned long)us);
}

static void cmdRead(const char *path) {
  if (!mount("read")) return;
  if (rec.on && !strcmp(path, rec.path)) flushBuf(true);  // show what's recorded so far
  FsFile f = sd.open(path, O_RDONLY);
  if (!f || f.isDir()) {
    if (f) f.close();
    return fail("read", "no such file");
  }
  uint32_t size = f.fileSize();
  uint32_t t0 = millis();
  static uint8_t buf[512];
  int n = f.read(buf, sizeof buf);
  if (n < 0) {
    f.close();
    mounted = false;
    return fail("read", "read error");
  }
  int odd = 0;
  for (int i = 0; i < n; i++) {
    uint8_t b = buf[i];
    if (b == 0 || (b < 32 && b != '\t' && b != '\r' && b != '\n')) odd++;
  }
  bool binary = n > 0 && odd * 50 > n;  // more than 2% control bytes
  Serial.printf("#sd,read,begin,%s,%lu,%s\n", path, (unsigned long)size, binary ? "binary" : "text");
  uint32_t done = 0;
  bool truncated = false;
  if (binary) {
    for (int off = 0; off < n; off += 16) {
      Serial.printf("#sd,hex,%04X,", off);
      for (int i = off; i < off + 16 && i < n; i++) Serial.printf("%02X ", buf[i]);
      Serial.println();
    }
    done = n;
    truncated = size > (uint32_t)n;
  } else {
    static char line[204];
    size_t used = 0;
    while (n > 0) {
      for (int i = 0; i < n; i++) {
        char c = (char)buf[i];
        if (c == '\r') continue;
        if (c == '\n' || used == sizeof line - 4) {
          line[used] = 0;
          Serial.printf("#sd,data,%s\n", line);
          used = 0;
          if (c == '\n') continue;
        }
        line[used++] = (c < 32 && c != '\t') ? '?' : c;
      }
      done += n;
      if (done >= kReadCap) {
        truncated = done < size;
        break;
      }
      if ((done & 4095) < sizeof buf) rl::poll();  // keep the radio going on long files
      n = f.read(buf, sizeof buf);
    }
    if (used) {
      line[used] = 0;
      Serial.printf("#sd,data,%s\n", line);
    }
  }
  f.close();
  Serial.printf("#sd,read,end,%s,%lu,%lu,%d\n", path, (unsigned long)done, (unsigned long)(millis() - t0),
                truncated ? 1 : 0);
}

static void cmdRemove(const char *name) {
  if (!okName(name)) return fail("rm", "only files in /BENCH can be deleted");
  if (!mount("rm")) return;
  char path[32];
  snprintf(path, sizeof path, "%s/%s", kDir, name);
  if (rec.on && !strcmp(path, rec.path)) return fail("rm", "that file is being recorded: stop first");
  if (!sd.exists(path)) return fail("rm", "no such file in /BENCH");
  if (!sd.remove(path)) return fail("rm", "delete failed");
  Serial.printf("#sd,rm,ok,%s\n", path);
}

// Before the 1 MiB speed test (sd_check.h mounts the card its own way).
inline void beforeSpeedTest(ap::LogOutput &out) {
  if (rec.on) recStop(out);
  if (mounted) sd.end();
  mounted = false;
}
inline void afterSpeedTest() {
  sd.end();
  mounted = false;
}

// Returns true if the line was an "sd ..." command.
inline bool handleLine(char *line, ap::LogOutput &out) {
  if (strncmp(line, "sd ", 3) != 0) return false;
  char *cmd = line + 3;
  while (*cmd == ' ') cmd++;
  char *args = strchr(cmd, ' ');
  if (args) {
    *args++ = 0;
    while (*args == ' ') args++;
  } else {
    args = (char *)"";
  }
  if (!strcmp(cmd, "info")) cmdInfo();
  else if (!strcmp(cmd, "ls")) cmdList(*args ? args : "/");
  else if (!strcmp(cmd, "write")) cmdWrite(args);
  else if (!strcmp(cmd, "read")) cmdRead(args);
  else if (!strcmp(cmd, "rm")) cmdRemove(args);
  else if (!strcmp(cmd, "rec") && !strcmp(args, "start")) recStart(out);
  else if (!strcmp(cmd, "rec") && !strcmp(args, "stop")) recStop(out);
  else fail(cmd, "unknown sd command (info, ls, write, read, rm, rec start|stop)");
  return true;
}

}  // namespace sdl
