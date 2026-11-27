#include "power.h"

#include <M5Unified.h>

#include "imu_task.h"

namespace power {
namespace {

constexpr uint32_t kPollMs = 2000;
uint32_t g_last = 0;
bool g_known = false;
int g_level = 0, g_mv = 0;
bool g_charging = false, g_usb = false;

}  // namespace

void update() {
  const uint32_t now = millis();
  if (g_known && now - g_last < kPollMs) return;
  g_last = now;
  imu::i2c_lock();
  const int level = M5.Power.getBatteryLevel();
  const int mv = M5.Power.getBatteryVoltage();
  const auto chg = M5.Power.isCharging();
  const int vbus = M5.Power.getVBUSVoltage();
  imu::i2c_unlock();
  if (level < 0) return;  // no battery / gauge not readable
  const bool first = !g_known;
  g_level = level > 100 ? 100 : level;
  g_mv = mv;
  g_charging = chg == m5::Power_Class::is_charging;
  g_usb = vbus > 4000;
  g_known = true;
  if (first) Serial.printf("battery %d%% %d mV%s\n", g_level, g_mv, g_charging ? " charging" : "");
}

bool known() { return g_known; }
int level() { return g_level; }
int millivolts() { return g_mv; }
bool charging() { return g_charging; }
bool usb() { return g_usb || g_charging; }
bool low() { return g_known && !g_charging && g_level <= 15; }

}  // namespace power
