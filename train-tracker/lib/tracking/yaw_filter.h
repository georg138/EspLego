#pragma once
#include <cmath>
#include <cstdint>

#include "sample.h"

namespace tracking {

// Positive yaw rate = counter-clockwise seen from above = left turn.
class YawFilter {
 public:
  struct Params {
    float still_window_s = 1.0f;     // stationary for this long -> recalibrate
    // BMI270 noise is ~0.003 g; a parked train with idle motors stays far
    // below this, a moving one (track vibration) far above.
    float still_accel_std_g = 0.015f;
    float still_gyro_std_dps = 1.0f;  // rejects slow hand rotation
    float still_gyro_mean_dps = 6.0f; // a real bias is never this large
    float still_break_dps = 4.0f;     // |yaw rate| above this = not stationary
    // Residual bias after calibration would otherwise drift the heading on
    // straights (1 deg/s = 60 deg/min); no curve is ever this slow.
    float deadband_dps = 0.7f;
    float lp_tau_s = 0.06f;           // smoothing for the segmenter's input
    float max_dt_s = 0.1f;            // clamp across gaps (replay seek, stalls)
  };

  YawFilter() = default;
  explicit YawFilter(const Params& p) : p_(p) {}

  void reset();
  void update(const Sample& s);

  // Smoothed, bias-corrected, 0 while standing still.
  float yaw_rate_dps() const { return rate_smooth_; }
  float heading_deg() const { return heading_; }  // accumulated, unwrapped
  // Unsmoothed (same time base as the accelerometer), 0 while standing still.
  float yaw_rate_raw_dps() const { return rate_raw_; }
  bool stationary() const { return stationary_; }
  bool calibrated() const { return calibrated_; }
  float bias_dps() const { return bias_[axis_] ; }
  int axis() const { return axis_; }          // 0..2 = x,y,z
  int axis_sign() const { return sign_; }     // +1 / -1
  // Unit gravity ("up") vector in the device frame from the last
  // stationary block; null until the first calibration.
  const float* up() const { return calibrated_ ? up_ : nullptr; }
  // Progress through the current stationary-detection window, 0..1.
  float calib_progress() const { return progress_; }
  // Gyro bias (deg/s, all three axes) of the last calibration.
  const float* bias() const { return bias_; }
  // Take a calibration from elsewhere (the "#cal" line of a recording): a
  // replayed run that starts moving straight away has no stationary second
  // to calibrate on.
  void set_calibration(const float bias[3], const float up[3]);
  // Gyro scale correction (true / measured), learned from closed laps; it
  // survives reset() since it belongs to the sensor, not the run.
  void set_scale(float k) { scale_ = k; }
  float scale() const { return scale_; }

 private:
  void finish_block();
  void restart_block(int64_t t_us);

  Params p_;
  int axis_ = 2;
  int sign_ = 1;
  float bias_[3] = {0, 0, 0};
  float up_[3] = {0, 0, 1};
  bool calibrated_ = false, stationary_ = false;
  float heading_ = 0, rate_smooth_ = 0, rate_raw_ = 0, progress_ = 0;
  float scale_ = 1.0f;
  int64_t last_t_ = 0;
  bool have_last_ = false;

  // running sums for the current detection block
  int64_t block_t0_ = 0;
  int n_ = 0;
  double sm_ = 0, sm2_ = 0;      // accel magnitude
  double sg_[3] = {0, 0, 0}, sg2_ = 0;
  double sa_[3] = {0, 0, 0};
};

}  // namespace tracking
