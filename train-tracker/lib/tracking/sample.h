#pragma once
#include <cstdint>

namespace tracking {

// One IMU reading. Gyro in deg/s, accel in g, time in microseconds on any
// monotonic clock (only differences matter).
struct Sample {
  int64_t t_us = 0;
  float gx = 0, gy = 0, gz = 0;
  float ax = 0, ay = 0, az = 0;
};

}  // namespace tracking
