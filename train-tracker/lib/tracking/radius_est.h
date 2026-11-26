#pragma once
#include <cstdint>

#include "sample.h"

namespace tracking {

// Absolute curve radius from the centripetal acceleration, independent of the
// train's speed: on a circle a = omega^2 * R, so over a whole curve
//   R = |sum(a_h - baseline)| / sum(omega^2)
// with a_h the accelerometer reading minus its component along gravity (the
// horizontal part, in the device frame, which turns with the car, so the
// centripetal direction stays fixed in it for the whole curve) and
// `baseline` the horizontal reading on the straight just before the curve
// (cancels local floor tilt). The signal is small (R40 at 0.2 m/s: ~0.013 g),
// so slow curves are flagged as not valid.
class RadiusEstimator {
 public:
  struct Params {
    // Baseline = running mean of the straight's horizontal accel, turning into
    // an exponential mean of this time constant on long straights (tilt changes).
    float baseline_tau_s = 3.0f;
    // Below this mean turn rate the centripetal accel drowns in tilt/vibration
    // (R40 at 20 deg/s is 0.004 g).
    float min_rate_dps = 20.0f;
    float min_curve_s = 0.3f;
    // LEGO R40 = 40 studs = 32 cm, BlueBrixx R56 = 44.8 cm; split between.
    float split_cm = 38.0f;
    // Anything outside is a bad reading (no centripetal signal, a jolt).
    float min_cm = 15.0f, max_cm = 120.0f;
    // Pooling (Pipeline): curves within this turn-rate ratio and time window
    // count as the same radius at the same speed.
    float pool_rate_tol = 0.12f;
    float pool_window_s = 40.0f;
  };

  RadiusEstimator() = default;
  explicit RadiusEstimator(const Params& p) : p_(p) {}
  void set_params(const Params& p) { p_ = p; }
  const Params& params() const { return p_; }
  void reset();

  // up: unit vector of gravity ("up") in the device frame, null until known.
  // curve: 0 straight, +1 left, -1 right (the segmenter's state after this sample).
  void update(const Sample& s, const float* up, bool stationary, int curve, float rate_dps);

  // Result of the curve that ended most recently (on this or an earlier sample).
  float last_cm() const { return last_cm_; }
  float last_weight() const { return last_w_; }
  bool last_valid() const { return last_valid_; }
  // Running estimate of the curve in progress.
  float live_cm() const;
  bool live_valid() const;

 private:
  bool valid(double cm, double w, int n, float dur_s) const;
  double estimate_cm(int sign) const;
  bool lat_known() const { return lat_n_ >= 2; }
  void finish();

  Params p_;
  int prev_curve_ = 0;
  int64_t last_t_ = 0, curve_t0_ = 0;
  bool have_t_ = false;
  float base_[3] = {0, 0, 0};
  int base_n_ = 0;
  // Learned direction of a LEFT curve's centripetal accel in the device frame
  // (fixed by how the device is mounted). Once known, only the component along
  // it counts: removes the noise of the other horizontal axis and any braking
  // or speeding up along the track.
  double lat_sum_[3] = {0, 0, 0};
  int lat_n_ = 0;
  int curve_sign_ = 0;
  double sa_[3] = {0, 0, 0};  // sum of baseline-corrected horizontal accel, g
  double sw_ = 0;             // sum of omega^2, (rad/s)^2
  int n_ = 0;
  float last_cm_ = 0, last_w_ = 0;
  bool last_valid_ = false;
};

}  // namespace tracking
