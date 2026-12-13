#pragma once
#include <cstddef>
#include <cstdint>

#include "trainlink.h"

// BMI270 sampling for the train node in its own FreeRTOS task (core 1), same chip setup as
// the CoreS3's (src/imu_task.cpp): 200 Hz, +-2000 dps, +-8 g, so both trains' data compare.
// Samples are kept as the chip's int16 counts; the packet carries the scale factors.
namespace nimu {

constexpr float kGyroDpsLsb = 2000.0f / 32768;
constexpr float kAccelGLsb = 8.0f / 32768;

bool begin();  // false if no IMU was found
bool pop(trainlink::ImuSample& s);
size_t dropped();      // samples lost to a full ring
uint32_t missed();     // samples the chip made that the task read too late (gaps > 1.5 periods)
uint32_t rate_hz();    // measured
// The internal I2C bus (BMI270, power chip) has no locking of its own: every other user
// (M5.update(), battery reads) must hold this lock.
void i2c_lock();
void i2c_unlock();
void set_paused(bool paused);  // while an OTA upload runs

}  // namespace nimu
