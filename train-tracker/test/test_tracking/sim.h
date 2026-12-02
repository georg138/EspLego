// Synthetic IMU generator for the host tests: a device lying flat (gravity on
// +z unless told otherwise) riding a track described as (duration, yaw rate)
// phases, with gyro bias, noise and motion vibration.
#pragma once
#include <cmath>
#include <cstdint>
#include <vector>

#include "pipeline.h"

struct Phase {
  float dur_s;
  float rate_dps;  // + = left
};

struct Sim {
  float bias_dps = 0.8f;
  float gyro_noise = 0.15f;
  float accel_noise = 0.003f;
  float vib_g = 0.03f;       // extra accel noise while moving
  int up_axis = 2;           // which accel axis carries gravity
  int up_sign = 1;
  float rate_hz = 200.0f;
  float jitter = 0.0f;       // fraction of the period
  float gyro_gain = 1.0f;    // gyro scale error (1.01 = reads 1 % high)
  int64_t t_us = 0;
  // Centripetal accel a = v * omega towards the inside of the curve, on the
  // device axis after up_axis (0 = off). Left curve = +lat.
  float speed_mps = 0.0f;
  // Constant horizontal gravity leak from an unlevel floor, on the third axis
  // (g), only once moving (parked calibration happens on level ground).
  float tilt_g = 0.0f;
  uint32_t rng = 12345;

  float uni() {  // [-1,1)
    rng = rng * 1664525u + 1013904223u;
    return (rng >> 8) / float(1 << 23) - 1.0f;
  }
  float gauss() { return (uni() + uni() + uni() + uni()) * 0.866f; }  // ~N(0,1)

  tracking::Sample make(float rate, bool moving) {
    tracking::Sample s;
    s.t_us = t_us;
    float g[3] = {gyro_noise * gauss(), gyro_noise * gauss(), gyro_noise * gauss()};
    g[up_axis] += up_sign * rate * gyro_gain + bias_dps;
    float a[3] = {0, 0, 0};
    a[up_axis] = up_sign * 1.0f;
    if (moving) {
      const float omega = rate * 3.14159265f / 180.0f;
      a[(up_axis + 1) % 3] += speed_mps * omega / 9.80665f;
      a[(up_axis + 2) % 3] += tilt_g;
    }
    const float n = accel_noise + (moving ? vib_g : 0.0f);
    for (int i = 0; i < 3; i++) a[i] += n * gauss();
    s.gx = g[0]; s.gy = g[1]; s.gz = g[2];
    s.ax = a[0]; s.ay = a[1]; s.az = a[2];
    return s;
  }

  // Run through the pipeline; `moving` false = parked.
  void run(tracking::Pipeline& p, float dur_s, float rate, bool moving = true) {
    const float dt = 1e6f / rate_hz;
    const int n = int(dur_s * rate_hz);
    for (int i = 0; i < n; i++) {
      p.feed(make(rate, moving));
      t_us += int64_t(dt * (1.0f + jitter * uni()));
    }
  }
  void run(tracking::Pipeline& p, const std::vector<Phase>& ph) {
    for (const auto& x : ph) run(p, x.dur_s, x.rate_dps);
  }
};

// n pieces of 22.5 deg at the given turn rate (negative = right).
inline Phase curve(int pieces, float rate_dps) {
  return {pieces * 22.5f / std::fabs(rate_dps), rate_dps};
}
