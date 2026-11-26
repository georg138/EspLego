#pragma once
#include <cstddef>
#include <cstdint>

#include "sample.h"

// BMI270 sampling in its own FreeRTOS task (core 1). The main loop drains the
// samples with pop(); the ring is lock-free so neither side ever blocks.
namespace imu {

bool begin();                       // false if no IMU was found
bool pop(tracking::Sample& s);
size_t dropped();                   // samples lost to a full ring
uint32_t rate_hz();                 // measured sample rate, for the status line
// The CoreS3's internal I2C bus (BMI270, touch, AXP2101 power chip) has no
// locking of its own: every user outside the IMU task (M5.update(), battery
// reads) must hold this lock, or a transaction can be cut by the IMU task.
void i2c_lock();
void i2c_unlock();
void set_paused(bool paused);       // stop sampling while an OTA upload runs

}  // namespace imu
