#include "standby.h"

#include <M5Unified.h>
#include <WiFi.h>
#include <esp_sleep.h>

#include "app.h"
#include "nodes.h"
#include "drive.h"
#include "net.h"
#include "power.h"
#include "rfid.h"
#include "servo.h"
#include "sdlog.h"
#include "web.h"

namespace standby {
namespace {

constexpr uint32_t kCountdownS = 30;
constexpr int kCriticalPct = 3;

// Survives deep sleep (RTC memory), not a power-off: set when going to sleep
// with the off timer armed.
RTC_DATA_ATTR bool g_off_timer_armed = false;

uint32_t g_last_active = 0;

void message(const char* line1, const char* line2, uint16_t color = TFT_WHITE) {
  sdlog::bus_lock();  // the LCD shares its SPI pins with the SD card
  M5.Display.setBrightness(160);  // also when dimmed, or right after boot
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setFont(&fonts::Font4);
  M5.Display.setTextColor(color);
  M5.Display.drawString(line1, 160, 100);
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setTextColor(TFT_LIGHTGREY);
  M5.Display.drawString(line2, 160, 135);
  M5.Display.setTextDatum(top_left);
  M5.Display.waitDisplay();
  sdlog::bus_unlock();
}

void power_off(const char* why) {
  Serial.printf("standby: power off (%s)\n", why);
  if (sdlog::recording()) sdlog::stop_recording();
  message("Switching off", "press the power button to turn on");
  delay(1500);  // let the SD task close the file, let the user read it
  M5.Power.powerOff();
}

// Battery empty: say so (it switches off right after the power button, which
// otherwise looks like a fault), long enough to read.
void battery_off() {
  Serial.printf("standby: power off (battery empty, %d %%)\n", power::level());
  if (sdlog::recording()) sdlog::stop_recording();
  char b[48];
  snprintf(b, sizeof b, "Battery empty (%d %%)", power::level());
  message(b, "charge via USB-C, then press power", TFT_RED);
  delay(4000);
  M5.Power.powerOff();
}

void deep_sleep() {
  const int sleep_s = g_settings.sleep_min * 60;
  const int off_s = g_settings.off_min * 60;
  Serial.printf("standby: deep sleep, off in %d s\n", off_s - sleep_s);
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  message("Sleeping", "touch the screen to wake");
  delay(1000);
  if (off_s > sleep_s) {
    g_off_timer_armed = true;
    M5.Power.deepSleep(uint64_t(off_s - sleep_s) * 1000000ULL, true);
  } else {
    // no separate off stage: sleep until touched
    g_off_timer_armed = false;
    M5.Power.deepSleep(M5.Power.sleep_no_timer, true);
  }
}

bool active() {
  static uint32_t last_reads = 0;
  const uint32_t r = rfid::reads();
  const bool tag = r != last_reads;
  last_reads = r;
  return tag || servo::powered() || !g_pipe.yaw.stationary() ||
         (nodes::online() && !g_fleet.train(1).yaw.stationary()) || M5.Touch.getCount() > 0 || sdlog::recording() ||
         g_replay.loaded || net::ota_active() || web::busy() || power::usb() ||
         (drive::linked() && (drive::is_auto() || drive::is_auto(1) || drive::pair_active()));
}

}  // namespace

void boot_check() {
  const bool timer = esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_TIMER;
  const bool armed = g_off_timer_armed;
  g_off_timer_armed = false;
  if (!(timer && armed)) return;
  // The off time was reached while asleep: switch off without starting anything.
  auto cfg = M5.config();
  cfg.internal_mic = false;
  cfg.internal_spk = false;
  M5.begin(cfg);
  M5.Display.setBrightness(0);
  M5.Power.powerOff();
}

void loop() {
  const uint32_t now = millis();
  if (g_last_active == 0 || active()) g_last_active = now;

  if (power::low() && power::level() <= kCriticalPct) battery_off();

  // Before the first stationary calibration stationary() is false = active,
  // so a freshly booted device never sleeps before it has settled.
  const int first_min = g_settings.sleep_min > 0 ? g_settings.sleep_min : g_settings.off_min;
  if (first_min <= 0) return;
  if (now - g_last_active < uint32_t(first_min) * 60000u) return;
  if (g_settings.sleep_min > 0) deep_sleep();
  else power_off("idle");
}

int seconds_to_sleep() {
  const int first_min = g_settings.sleep_min > 0 ? g_settings.sleep_min : g_settings.off_min;
  if (first_min <= 0 || g_last_active == 0) return -1;
  const uint32_t idle_s = (millis() - g_last_active) / 1000;
  const uint32_t total_s = uint32_t(first_min) * 60;
  if (idle_s + kCountdownS < total_s) return -1;
  return idle_s >= total_s ? 0 : int(total_s - idle_s);
}

}  // namespace standby
