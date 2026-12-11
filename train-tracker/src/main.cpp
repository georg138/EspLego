#include <M5Unified.h>

#include <cmath>

#include "api.h"
#include "app.h"
#include "drive.h"
#include "imu_task.h"
#include "net.h"
#include "power.h"
#include "rfid.h"
#include "sdlog.h"
#include "servo.h"
#include "standby.h"
#include "ui.h"

tracking::Pipeline g_pipe;
Settings g_settings;
ReplayState g_replay;

namespace {
constexpr const char* kLayoutPath = "/layout.txt";
uint32_t g_saved_layout = 0;      // g_pipe.layout_version() last saved / loaded

// The layout learned so far is kept on the SD card across sleep and reboots.
void load_layout() {
  std::string t;
  if (sdlog::read_text(kLayoutPath, &t) && g_pipe.load_layout(t))
    Serial.printf("layout loaded: %d routes\n", int(g_pipe.layout.routes().size()));
  g_saved_layout = g_pipe.layout_version();
}

// Live only (a replay's layout is not the real one): after every change.
void save_layout() {
  if (g_replay.loaded || g_pipe.layout_version() == g_saved_layout) return;
  g_saved_layout = g_pipe.layout_version();
  // also when empty (after RESET): it keeps the learned gyro scale
  if (!sdlog::write_text(kLayoutPath, g_pipe.save_layout())) Serial.println("layout save failed");
}

tracking::Sample g_pending;       // replay sample read ahead but not yet due
bool g_have_pending = false;
double g_replay_clock_us = 0;     // position in the recorded timeline
uint32_t g_replay_ms = 0;
}  // namespace

void app_settings_changed() {
  g_settings.apply(g_pipe);
  g_settings.save();
}

// RESET: forget the layout too (save_layout() then saves an empty one).
void app_reset_tracking() { g_pipe.reset(); }

// The calibration at REC time, so a replay of a run that starts moving at
// once still has one.
void app_rec_start() {
  if (g_replay.loaded || !sdlog::present() || sdlog::recording()) return;
  char cal[128] = "";
  if (g_pipe.yaw.calibrated()) {
    const float* b = g_pipe.yaw.bias();
    const float* u = g_pipe.yaw.up();
    snprintf(cal, sizeof cal, "#cal,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f", b[0], b[1], b[2], u[0], u[1], u[2]);
  }
  sdlog::start_recording(cal);
}

void app_load_layout(const std::string& text) {
  if (g_replay.loaded || !g_pipe.load_layout(text)) return;
  // load_layout() leaves layout_version alone: save_layout() would not notice
  g_saved_layout = g_pipe.layout_version() - 1;
}

void app_replay_start(const char* name) {
  if (!sdlog::replay_open(name)) return;
  // frozen: the run is replayed on the frozen layout (test the locating)
  const std::string frozen = g_pipe.frozen() ? g_pipe.save_layout() : std::string();
  g_pipe.reset();
  g_pipe.set_drive(false, 0);  // the recording's own (#drv lines), if it has any
  g_settings.apply(g_pipe);  // new thresholds take effect on every replay
  if (!frozen.empty()) g_pipe.load_layout(frozen);
  snprintf(g_replay.name, sizeof g_replay.name, "%s", name);
  g_replay.active = g_replay.loaded = true;
  g_replay.progress = 0;
  g_have_pending = false;
  g_replay_clock_us = 0;
  g_replay_ms = millis();
}

void app_replay_stop() {
  sdlog::replay_close();
  g_replay.active = g_replay.loaded = false;
  g_pipe.reset();
  g_settings.apply(g_pipe);
  load_layout();  // back to the real one
}

// Feed the recorded samples that are due; the same Pipeline::feed() as live data.
static void replay_step() {
  if (!g_replay.active) return;
  const uint32_t now = millis();
  g_replay_clock_us += double(now - g_replay_ms) * 1000.0 * g_replay.speed;
  g_replay_ms = now;
  const uint32_t budget = now + 15;  // leave the main loop time for the screen
  for (;;) {
    if (!g_have_pending) {
      if (!sdlog::replay_next(g_pending)) {
        g_replay.active = false;
        sdlog::replay_close();
        break;
      }
      g_have_pending = true;
      float b[3], u[3];
      if (!g_pipe.yaw.calibrated() && sdlog::replay_cal(b, u)) g_pipe.yaw.set_calibration(b, u);
    }
    if (g_pending.t_us > g_replay_clock_us) break;
    if (std::isnan(g_pending.gx)) g_pipe.set_drive(g_pending.gy > 0.5f, int(g_pending.gz), g_pending.ax);  // #drv
    else g_pipe.feed(g_pending);
    g_have_pending = false;
    if (millis() > budget) break;
  }
  if (g_replay.active) g_replay.progress = sdlog::replay_progress();
}

void setup() {
  standby::boot_check();  // may power off right here (off time reached asleep)
  auto cfg = M5.config();
  cfg.internal_mic = false;
  cfg.internal_spk = false;
  M5.begin(cfg);

  g_settings.load();
  g_settings.apply(g_pipe);
  ui::begin();
  sdlog::begin();
  load_layout();
  if (!imu::begin()) ui::show_error("IMU not found");
  net::begin();
  drive::begin();
  api::begin();
  // 5 V on the Grove ports (RFID2, servo) on battery; AW9523/AXP2101 are on
  // the internal I2C bus the IMU task is already using.
  imu::i2c_lock();
  M5.Power.setExtOutput(true);
  const bool ext5v = M5.Power.getExtOutput();
  imu::i2c_unlock();
  Serial.printf("ext 5V out: %s\n", ext5v ? "on" : "OFF (canceled)");
  rfid::begin();
  servo::begin();
}

void loop() {
  imu::i2c_lock();  // touch + buttons share the IMU's I2C bus
  M5.update();
  imu::i2c_unlock();
  power::update();
  servo::loop();
  standby::loop();

  tracking::Sample s;
  while (imu::pop(s)) {
    if (g_replay.loaded) continue;  // replay owns the pipeline
    g_pipe.feed(s);
    sdlog::push(s);
  }
  replay_step();
  save_layout();
  net::loop();
  drive::loop();
  api::drain();
  api::publish();
  ui::update();
  delay(1);
}
