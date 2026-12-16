#include "sdlog.h"

#include <cmath>

#include <M5Unified.h>
#include <SD.h>
#include <SPI.h>
#include <esp_heap_caps.h>

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "spsc_ring.h"

namespace sdlog {
namespace {

constexpr size_t kRing = 4096;       // ~20 s of samples between main loop and SD task
constexpr size_t kWriteBuf = 4096;   // one SD write per ~4 KB (~65 lines)
constexpr int kMaxFiles = 64;
constexpr uint32_t kHist = 65536;    // rewrite history for write-error recovery (~6 s)
constexpr uint32_t kFlushMs = 1000;  // keeps a power loss to <= 1 s of data

SemaphoreHandle_t g_mtx = nullptr;
bool g_present = false;
std::atomic<int64_t> g_free{-1};
std::atomic<bool> g_free_dirty{false};
std::atomic<uint32_t> g_closed{0};  // recordings finished (file closed) since boot

tracking::SpscRing<tracking::Sample> g_ring;

// One CSV row; a drive marker (gx NaN, see push_drive) as
// "#drv,<t>,<known>,<pct>,<level>" (level -1: unknown).
int format_row(char* out, const tracking::Sample& s, int64_t t0) {
  const bool b = (s.t_us & kTrainB) != 0;
  const long long t = static_cast<long long>((s.t_us & ~kTrainB) - t0);
  if (std::isnan(s.gx)) {
    if (s.gy >= 2)  // push_pair
      return snprintf(out, 128, "#x,%lld,%d,%d,%d,%d\n", t, int(s.gz), int(s.ax), int(s.ay), int(s.az));
    return snprintf(out, 128, "#drv%s,%lld,%d,%d,%.1f\n", b ? "b" : "", t, int(s.gy), int(s.gz), s.ax);
  }
  if (b)
    return snprintf(out, 128, "#b,%lld,%.3f,%.3f,%.3f,%.5f,%.5f,%.5f\n", t, s.gx, s.gy, s.gz, s.ax,
                    s.ay, s.az);
  return snprintf(out, 128, "%lld,%.3f,%.3f,%.3f,%.5f,%.5f,%.5f\n", t, s.gx, s.gy, s.gz, s.ax, s.ay,
                  s.az);
}
std::atomic<int> g_cmd{0};  // 1 = start, 2 = stop
std::atomic<bool> g_rec{false}, g_err{false};
std::atomic<uint32_t> g_bytes{0};
std::atomic<uint32_t> g_retries{0};  // write errors recovered from in this recording
std::atomic<uint32_t> g_gaps{0};     // ... of which lost data (more than the history)
char g_errmsg[64] = "";
char g_recname[20] = "";
char g_note[256] = "";
volatile uint32_t g_rec_t0_ms = 0, g_rec_t_ms = 0;

struct FileInfo { char name[20]; uint32_t size; };
FileInfo g_files[kMaxFiles];
int g_nfiles = 0;

File g_rf;
char g_rbuf[4096];
int g_rlen = 0, g_rpos = 0;
uint32_t g_rsize = 0;
float g_cal[6], g_cal_b[6];
bool g_cal_ok = false, g_cal_b_ok = false;

struct Lock {
  Lock() { bus_lock(); }
  ~Lock() { bus_unlock(); }
};

bool mount() {  // caller holds the lock
  if (g_present) return true;
  int cs = M5.getPin(m5::pin_name_t::sd_spi_cs);
  int sck = M5.getPin(m5::pin_name_t::sd_spi_sclk);
  int miso = M5.getPin(m5::pin_name_t::sd_spi_miso);
  int mosi = M5.getPin(m5::pin_name_t::sd_spi_mosi);
  if (cs < 0) cs = 4;      // CoreS3 fallbacks, shared with the LCD bus
  if (sck < 0) sck = 36;
  if (miso < 0) miso = 35;
  if (mosi < 0) mosi = 37;
  SPI.begin(sck, miso, mosi, cs);
  g_present = SD.begin(cs, SPI, 25000000);
  if (g_present) g_free_dirty = true;
  return g_present;
}

// parse "run_NNN.csv" -> NNN, or -1
int run_index(const char* n) {
  if (strncmp(n, "run_", 4) != 0) return -1;
  char* e;
  long v = strtol(n + 4, &e, 10);
  return (e != n + 4 && strcmp(e, ".csv") == 0) ? int(v) : -1;
}

// Returns the highest run index (-1 if none). With fill, also loads g_files
// with the newest kMaxFiles runs; the SD task passes false so it never
// rewrites the list the UI is reading.
int scan(bool fill) {  // caller holds the lock
  if (fill) g_nfiles = 0;
  int maxidx = -1;
  File root = SD.open("/");
  if (!root) { g_present = false; return -1; }
  for (File f = root.openNextFile(); f; f = root.openNextFile()) {
    const char* nm = f.name();
    const int idx = f.isDirectory() ? -1 : run_index(nm);
    if (idx >= 0) {
      if (idx > maxidx) maxidx = idx;
      if (!fill) { f.close(); continue; }
      FileInfo fi;
      snprintf(fi.name, sizeof fi.name, "%s", nm);
      fi.size = f.size();
      if (g_nfiles < kMaxFiles) {
        g_files[g_nfiles++] = fi;
      } else {  // full: replace the lowest-indexed entry if this one is newer
        int lo = 0;
        for (int i = 1; i < kMaxFiles; i++)
          if (run_index(g_files[i].name) < run_index(g_files[lo].name)) lo = i;
        if (idx > run_index(g_files[lo].name)) g_files[lo] = fi;
      }
    }
    f.close();
  }
  root.close();
  for (int i = 1; fill && i < g_nfiles; i++) {  // insertion sort by run index
    FileInfo k = g_files[i];
    int j = i - 1;
    while (j >= 0 && run_index(g_files[j].name) > run_index(k.name)) { g_files[j + 1] = g_files[j]; j--; }
    g_files[j + 1] = k;
  }
  return maxidx;
}

void update_free() {  // slow on big cards (walks the FAT): SD task only
  Lock l;
  if (g_present) g_free = int64_t(SD.totalBytes()) - int64_t(SD.usedBytes());
}

void sd_task(void*) {
  File f;
  static char buf[kWriteBuf + 128];
  size_t n = 0;
  int64_t t0 = -1;
  uint32_t last_flush = 0;
  bool open = false;

  char path[32] = "";
  // Every byte of the recording also goes into this history ring (PSRAM), so
  // a failed write can be repaired without losing data. A failed write leaves
  // the FatFs file in an error state (every later write fails too); how much
  // of the recent data reached the card is unknown. So: reopen in append mode
  // (remounting if needed), read the size the card really has, and rewrite
  // everything after it from the history.
  static uint8_t* hist = nullptr;
  if (!hist) {
    hist = static_cast<uint8_t*>(heap_caps_malloc(kHist, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  }
  uint32_t stream = 0;  // bytes the file should have
  auto remember = [&](const uint8_t* d, size_t len) {
    if (!hist) return;
    for (size_t i = 0; i < len; i++) hist[(stream + i) % kHist] = d[i];
  };
  auto recover = [&]() -> bool {  // caller has already added the data to `stream`
    for (int attempt = 0; attempt < 4; attempt++) {
      vTaskDelay(pdMS_TO_TICKS(100 << attempt));
      Lock l;
      f.close();
      if (attempt >= 1) {  // the card itself may need a fresh start
        SD.end();
        g_present = false;
        if (!mount()) continue;
      }
      f = SD.open(path, FILE_APPEND);
      if (!f) continue;
      const uint32_t have = f.size();
      if (hist && have <= stream && stream - have <= kHist) {
        bool ok = true;
        for (uint32_t pos = have; ok && pos < stream;) {  // in contiguous pieces of the ring
          const uint32_t off = pos % kHist;
          const uint32_t len = std::min<uint32_t>(stream - pos, kHist - off);
          ok = f.write(hist + off, len) == len;
          pos += len;
        }
        if (ok) {
          Serial.printf("sdlog: recovered, rewrote %u B\n", unsigned(stream - have));
          return true;
        }
        continue;
      }
      // more lost than the history holds: leave a gap, but a clean one
      // (terminate the half-written line so it cannot merge with the next)
      if (f.write(reinterpret_cast<const uint8_t*>("\n"), 1) == 1) {
        g_gaps++;
        stream = f.size();
        return true;
      }
    }
    return false;
  };
  auto put = [&](const uint8_t* d, size_t len) {
    remember(d, len);
    stream += len;
    g_bytes = stream;
    size_t w;
    { Lock l; w = f.write(d, len); }
    if (w == len) return;
    Serial.printf("sdlog: write %u/%u at %u B, %u s\n", unsigned(w), unsigned(len),
                  unsigned(stream), unsigned((millis() - g_rec_t0_ms) / 1000));
    if (recover()) {
      ++g_retries;
    } else {
      snprintf(g_errmsg, sizeof g_errmsg, "write failed at %u KB, %u s",
               unsigned(stream / 1024), unsigned((millis() - g_rec_t0_ms) / 1000));
      g_err = true;
    }
  };
  auto write_out = [&]() {
    if (n && open) put(reinterpret_cast<uint8_t*>(buf), n);
    n = 0;
  };
  auto close_file = [&]() {
    write_out();
    { Lock l; f.close(); }
    open = false;
    g_rec = false;
    g_free_dirty = true;
    ++g_closed;  // tells the UI the file list changed
  };

  for (;;) {
    const int cmd = g_cmd.exchange(0);
    if (cmd == 1 && !open) {
      int idx;
      bool ok;
      {
        Lock l;
        ok = mount();
        idx = ok ? scan(false) + 1 : 0;
        if (ok) {
          snprintf(g_recname, sizeof g_recname, "run_%03d.csv", idx);
          snprintf(path, sizeof path, "/%s", g_recname);
          f = SD.open(path, FILE_WRITE);
          ok = bool(f);
        }
      }
      g_err = !ok;
      g_retries = 0;
      snprintf(g_errmsg, sizeof g_errmsg, "%s", ok ? "" : "open failed");
      if (ok) {
        char hdr[300];
        const int hl = snprintf(hdr, sizeof hdr, "t_us,gx,gy,gz,ax,ay,az\n%s%s", g_note,
                                g_note[0] ? "\n" : "");
        stream = 0;
        g_gaps = 0;
        put(reinterpret_cast<const uint8_t*>(hdr), hl);
        g_ring.clear();
        t0 = -1;
        open = true;
        g_rec_t0_ms = g_rec_t_ms = millis();
        last_flush = millis();
        g_rec = true;
      }
    }

    tracking::Sample s;
    while (open && g_ring.pop(s)) {
      if (t0 < 0) t0 = s.t_us & ~kTrainB;
      n += format_row(buf + n, s, t0);
      g_rec_t_ms = millis();
      if (n >= kWriteBuf) write_out();
    }

    if (open) {
      if (cmd == 2 || g_err) {
        // main loop stopped pushing before sending the command, so this drains everything
        while (g_ring.pop(s)) {
          if (t0 < 0) t0 = s.t_us & ~kTrainB;
          n += format_row(buf + n, s, t0);
          if (n >= kWriteBuf) write_out();
        }
        close_file();
      } else if (millis() - last_flush >= kFlushMs) {
        write_out();
        if (open && !g_err) { Lock l; f.flush(); }
        last_flush = millis();
      }
    }

    if (!open && g_free_dirty.exchange(false)) update_free();
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

}  // namespace

void bus_lock() { if (g_mtx) xSemaphoreTake(g_mtx, portMAX_DELAY); }
void bus_unlock() { if (g_mtx) xSemaphoreGive(g_mtx); }

void begin() {
  g_mtx = xSemaphoreCreateMutex();
  auto* store = static_cast<tracking::Sample*>(
      heap_caps_malloc(kRing * sizeof(tracking::Sample), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!store)
    store = static_cast<tracking::Sample*>(malloc(kRing * sizeof(tracking::Sample)));
  g_ring.init(store, store ? kRing : 2);
  { Lock l; mount(); }
  xTaskCreatePinnedToCore(sd_task, "sdlog", 6144, nullptr, 1, nullptr, 0);
}

bool present() { return g_present; }

bool write_text(const char* path, const std::string& text) {
  Lock l;
  if (!mount()) return false;
  char tmp[48];
  snprintf(tmp, sizeof tmp, "%s.tmp", path);
  File f = SD.open(tmp, FILE_WRITE);
  if (!f) return false;
  const size_t n = f.write(reinterpret_cast<const uint8_t*>(text.data()), text.size());
  f.close();
  if (n != text.size()) {
    SD.remove(tmp);
    return false;
  }
  SD.remove(path);
  return SD.rename(tmp, path);
}

bool read_text(const char* path, std::string* text) {
  Lock l;
  if (!mount()) return false;
  File f = SD.open(path, FILE_READ);
  if (!f) return false;
  text->clear();
  text->reserve(f.size());
  char b[256];
  for (;;) {
    const int n = f.read(reinterpret_cast<uint8_t*>(b), sizeof b);
    if (n <= 0) break;
    text->append(b, n);
  }
  f.close();
  return true;
}

bool remove_file(const char* path) {
  Lock l;
  if (!mount()) return false;
  return SD.remove(path);
}

void start_recording(const char* note) {
  snprintf(g_note, sizeof g_note, "%s", note ? note : "");
  g_cmd = 1;
}
void stop_recording() {
  g_rec = false;  // main loop stops pushing; the task then drains and closes
  g_cmd = 2;
}
bool recording() { return g_rec; }
uint32_t closed_count() { return g_closed; }
void notify_list_changed() { g_free_dirty = true; ++g_closed; }
void push(const tracking::Sample& s) { if (g_rec) g_ring.push(s); }
void push_b(const tracking::Sample& s) {
  if (!g_rec) return;
  tracking::Sample m = s;
  m.t_us |= kTrainB;
  g_ring.push(m);
}
void push_pair(int64_t t_us, int state, int holder, int why_a, int why_b) {
  if (!g_rec) return;
  tracking::Sample m;
  m.t_us = t_us;
  m.gx = NAN;
  m.gy = 2.0f;
  m.gz = float(state);
  m.ax = float(holder);
  m.ay = float(why_a);
  m.az = float(why_b);
  g_ring.push(m);
}
void push_drive(int64_t t_us, bool known, int pct, float level, int train) {
  if (!g_rec) return;
  tracking::Sample m;
  m.t_us = train ? t_us | kTrainB : t_us;
  m.gx = NAN;
  m.gy = known ? 1.0f : 0.0f;
  m.gz = float(pct);
  m.ax = level;
  g_ring.push(m);
}
const char* rec_name() { return g_recname; }
uint32_t rec_bytes() { return g_bytes; }
uint32_t rec_seconds() { return (g_rec_t_ms - g_rec_t0_ms) / 1000; }
size_t rec_dropped() { return g_ring.dropped(); }
bool rec_error() { return g_err; }
uint32_t rec_retries() { return g_retries; }
uint32_t rec_gaps() { return g_gaps; }
const char* rec_error_text() { return g_errmsg; }
int64_t free_bytes() {
  const int64_t f = g_free;
  return f < 0 ? -1 : f - int64_t(g_rec ? g_bytes.load() : 0);
}

void refresh_list() {
  Lock l;
  if (!mount()) { g_nfiles = 0; return; }
  scan(true);
}
int file_count() { return g_nfiles; }
const char* file_name(int i) { return (i >= 0 && i < g_nfiles) ? g_files[i].name : ""; }
uint32_t file_size(int i) { return (i >= 0 && i < g_nfiles) ? g_files[i].size : 0; }

bool replay_open(const char* name) {
  replay_close();
  char path[40];
  snprintf(path, sizeof path, "/%s", name);
  Lock l;
  if (!mount()) return false;
  g_rf = SD.open(path, FILE_READ);
  if (!g_rf) return false;
  g_rsize = g_rf.size();
  g_rlen = g_rpos = 0;
  g_cal_ok = g_cal_b_ok = false;
  return true;
}

void replay_close() {
  Lock l;
  if (g_rf) g_rf.close();
}

static bool parse_line(char* line, tracking::Sample& s) {
  char* e;
  const long long t = strtoll(line, &e, 10);
  if (e == line || *e != ',') return false;  // header or garbage
  float v[6];
  for (int i = 0; i < 6; i++) {
    char* p = e + 1;
    v[i] = strtof(p, &e);
    if (e == p || (i < 5 && *e != ',')) return false;
  }
  if (*e != 0 && *e != '\r') return false;  // a line merged with a half-written one
  s.t_us = t;
  s.gx = v[0]; s.gy = v[1]; s.gz = v[2];
  s.ax = v[3]; s.ay = v[4]; s.az = v[5];
  return true;
}

bool replay_next(tracking::Sample& s) {
  if (!g_rf) return false;
  for (;;) {
    char* nl = static_cast<char*>(memchr(g_rbuf + g_rpos, '\n', g_rlen - g_rpos));
    if (!nl) {
      const int rem = g_rlen - g_rpos;
      memmove(g_rbuf, g_rbuf + g_rpos, rem);
      g_rpos = 0;
      g_rlen = rem;
      if (g_rlen >= int(sizeof g_rbuf) - 1) { g_rlen = 0; continue; }  // a line this long is junk
      int got;
      { Lock l; got = g_rf.read(reinterpret_cast<uint8_t*>(g_rbuf) + g_rlen, sizeof g_rbuf - g_rlen); }
      if (got <= 0) return false;
      g_rlen += got;
      continue;
    }
    *nl = 0;
    char* line = g_rbuf + g_rpos;
    g_rpos = int(nl - g_rbuf) + 1;
    const bool drvb = strncmp(line, "#drvb,", 6) == 0;
    if (drvb || strncmp(line, "#drv,", 5) == 0) {
      long long t = 0;
      int known = 0, pct = 0;
      float level = -1;  // older recordings: no level
      if (sscanf(line + (drvb ? 6 : 5), "%lld,%d,%d,%f", &t, &known, &pct, &level) >= 3) {
        s = tracking::Sample{};
        s.t_us = drvb ? t | kTrainB : t;
        s.gx = NAN;
        s.gy = float(known);
        s.gz = float(pct);
        s.ax = level;
        return true;
      }
      continue;
    }
    if (strncmp(line, "#cal,", 5) == 0) {
      g_cal_ok = sscanf(line + 5, "%f,%f,%f,%f,%f,%f", &g_cal[0], &g_cal[1], &g_cal[2],
                        &g_cal[3], &g_cal[4], &g_cal[5]) == 6;
      continue;
    }
    if (strncmp(line, "#calb,", 6) == 0) {
      g_cal_b_ok = sscanf(line + 6, "%f,%f,%f,%f,%f,%f", &g_cal_b[0], &g_cal_b[1], &g_cal_b[2],
                          &g_cal_b[3], &g_cal_b[4], &g_cal_b[5]) == 6;
      continue;
    }
    if (strncmp(line, "#b,", 3) == 0) {
      if (parse_line(line + 3, s)) {
        s.t_us |= kTrainB;
        return true;
      }
      continue;
    }
    if (parse_line(line, s)) return true;
  }
}

bool replay_cal(float bias[3], float up[3]) {
  if (!g_cal_ok) return false;
  for (int i = 0; i < 3; i++) { bias[i] = g_cal[i]; up[i] = g_cal[3 + i]; }
  return true;
}

bool replay_cal_b(float bias[3], float up[3]) {
  if (!g_cal_b_ok) return false;
  for (int i = 0; i < 3; i++) { bias[i] = g_cal_b[i]; up[i] = g_cal_b[3 + i]; }
  return true;
}

float replay_progress() {
  if (!g_rf || g_rsize == 0) return 1.0f;
  float p;
  { Lock l; p = float(g_rf.position()) / float(g_rsize); }
  return p > 1 ? 1 : p;
}

}  // namespace sdlog
