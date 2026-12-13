#include "imu.h"

#include <M5Unified.h>
#include <esp_timer.h>

#include "node_core.h"
#include "spsc_ring.h"

namespace nimu {
namespace {

constexpr size_t kRing = 1024;  // ~5 s at 200 Hz
// The chip's output clock is free-running: poll faster than it and take a sample only when it
// says "new gyro data" (as on the CoreS3).
constexpr uint32_t kPollMs = 2;
constexpr uint32_t kPeriodUs = 5000;

trainlink::ImuSample g_store[kRing];
tracking::SpscRing<trainlink::ImuSample> g_ring;
volatile uint32_t g_rate = 0, g_missed = 0;
volatile bool g_paused = false;
SemaphoreHandle_t g_i2c = xSemaphoreCreateMutex();

void task(void*) {
  TickType_t wake = xTaskGetTickCount();
  uint32_t count = 0;
  int64_t t_rate = esp_timer_get_time(), t_last = 0;
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(kPollMs));
    if (g_paused) {
      count = 0;
      t_rate = esp_timer_get_time();
      t_last = 0;
      continue;
    }
    xSemaphoreTake(g_i2c, portMAX_DELAY);
    const auto mask = M5.Imu.update();
    xSemaphoreGive(g_i2c);
    if (!(mask & m5::IMU_Class::sensor_mask_gyro)) continue;
    const int64_t t = esp_timer_get_time();
    const auto& d = M5.Imu.getImuData();
    trainlink::ImuSample s;
    s.a[0] = node::to_counts(d.accel.x, kAccelGLsb);
    s.a[1] = node::to_counts(d.accel.y, kAccelGLsb);
    s.a[2] = node::to_counts(d.accel.z, kAccelGLsb);
    s.g[0] = node::to_counts(d.gyro.x, kGyroDpsLsb);
    s.g[1] = node::to_counts(d.gyro.y, kGyroDpsLsb);
    s.g[2] = node::to_counts(d.gyro.z, kGyroDpsLsb);
    const int64_t dt = t_last ? t - t_last : kPeriodUs;
    t_last = t;
    if (dt > kPeriodUs * 3 / 2) g_missed = g_missed + uint32_t((dt + kPeriodUs / 2) / kPeriodUs - 1);
    s.dt_us = uint16_t(dt > 65535 ? 65535 : dt);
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
  M5.Imu.setCalibration(0, 0, 0);  // our own bias handling, no hidden auto-offsets
  if (M5.Imu.getType() == m5::imu_bmi270) {
    // As on the CoreS3: both sensors at 200 Hz in performance mode (ACC_CONF=0xA9,
    // GYR_CONF=0xE9); the +-2000 dps / +-8 g ranges stay. The chip's address is whichever
    // M5Unified found it at.
    const uint8_t addr = M5.Imu.getImuInstancePtr(0)->getAddress();
    M5.In_I2C.writeRegister8(addr, 0x40, 0xA9, 400000);
    M5.In_I2C.writeRegister8(addr, 0x42, 0xE9, 400000);
  }
  g_ring.init(g_store, kRing);
  xTaskCreatePinnedToCore(task, "imu", 4096, nullptr, 5, nullptr, 1);
  return true;
}

bool pop(trainlink::ImuSample& s) { return g_ring.pop(s); }
size_t dropped() { return g_ring.dropped(); }
uint32_t missed() { return g_missed; }
uint32_t rate_hz() { return g_rate; }
void set_paused(bool paused) { g_paused = paused; }
void i2c_lock() { xSemaphoreTake(g_i2c, portMAX_DELAY); }
void i2c_unlock() { xSemaphoreGive(g_i2c); }

}  // namespace nimu
