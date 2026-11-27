#include <M5Unified.h>

#include "app.h"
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
tracking::Sample g_pending;       // replay sample read ahead but not yet due
bool g_have_pending = false;
double g_replay_clock_us = 0;     // position in the recorded timeline
uint32_t g_replay_ms = 0;
}  // namespace

void app_settings_changed() {
  g_settings.apply(g_pipe);
  g_settings.save();
}

void app_reset_tracking() { g_pipe.reset(); }

void app_replay_start(const char* name) {
  if (!sdlog::replay_open(name)) return;
  g_pipe.reset();
  g_settings.apply(g_pipe);  // new thresholds take effect on every replay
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
    g_pipe.feed(g_pending);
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
  if (!imu::begin()) ui::show_error("IMU not found");
  net::begin();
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
  net::loop();
  ui::update();
  delay(1);
}
