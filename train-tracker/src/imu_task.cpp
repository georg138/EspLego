#include "imu_task.h"

#include <M5Unified.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>

#include "spsc_ring.h"

namespace imu {
namespace {

constexpr size_t kRing = 2048;  // ~10 s of samples at 200 Hz
// The chip's 200 Hz output clock is free-running and asynchronous to ours, so
// poll faster than that and take a sample only when the chip says "new gyro
// data"; polling at exactly 5 ms would eventually skip or double samples.
constexpr uint32_t kPollMs = 2;

tracking::SpscRing<tracking::Sample> g_ring;
volatile uint32_t g_rate = 0;
volatile bool g_paused = false;
SemaphoreHandle_t g_i2c = xSemaphoreCreateMutex();

void task(void*) {
  TickType_t wake = xTaskGetTickCount();
  uint32_t count = 0;
  int64_t t_rate = esp_timer_get_time();
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(kPollMs));
    if (g_paused) {
      count = 0;
      t_rate = esp_timer_get_time();
      continue;
    }
    xSemaphoreTake(g_i2c, portMAX_DELAY);
    const auto mask = M5.Imu.update();
    xSemaphoreGive(g_i2c);
    if (!(mask & m5::IMU_Class::sensor_mask_gyro)) continue;
    const int64_t t = esp_timer_get_time();
    const auto& d = M5.Imu.getImuData();
    tracking::Sample s;
    s.t_us = t;
    s.ax = d.accel.x; s.ay = d.accel.y; s.az = d.accel.z;
    s.gx = d.gyro.x;  s.gy = d.gyro.y;  s.gz = d.gyro.z;
    g_ring.push(s);
    if (++count == 400) {
      g_rate = static_cast<uint32_t>(count * 1000000ULL / uint64_t(t - t_rate));
      count = 0;
      t_rate = t;
    }
  }
}

}  // namespace

bool begin() {
  if (!M5.Imu.isEnabled()) return false;
  M5.Imu.setCalibration(0, 0, 0);  // we do our own bias handling, no hidden auto-offsets
  if (M5.Imu.getType() == m5::imu_bmi270) {
    // M5Unified leaves the BMI270 at its reset defaults (accel 100 Hz, gyro
    // 200 Hz in power-optimised mode). Run both at 200 Hz in performance mode:
    // ACC_CONF=0xA9, GYR_CONF=0xE9. The +-2000 dps range stays (M5Unified's
    // unit conversion assumes it): 0.061 dps/LSB, fine for curves >= 10 dps.
    M5.In_I2C.writeRegister8(0x68, 0x40, 0xA9, 400000);
    M5.In_I2C.writeRegister8(0x68, 0x42, 0xE9, 400000);
  }
  auto* store = static_cast<tracking::Sample*>(
      heap_caps_malloc(kRing * sizeof(tracking::Sample), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!store)
    store = static_cast<tracking::Sample*>(malloc(kRing * sizeof(tracking::Sample)));
  if (!store) return false;
  g_ring.init(store, kRing);
  xTaskCreatePinnedToCore(task, "imu", 4096, nullptr, 5, nullptr, 1);
  return true;
}

bool pop(tracking::Sample& s) { return g_ring.pop(s); }
size_t dropped() { return g_ring.dropped(); }
uint32_t rate_hz() { return g_rate; }
void set_paused(bool paused) { g_paused = paused; }
void i2c_lock() { xSemaphoreTake(g_i2c, portMAX_DELAY); }
void i2c_unlock() { xSemaphoreGive(g_i2c); }

}  // namespace imu
