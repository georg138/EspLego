#pragma once
#include <cstdint>

#include "sample.h"

namespace tracking {

// Absolute curve radius from the centripetal acceleration, independent of the
// train's speed: on a circle a = omega^2 * R, so over a whole curve
//   R = sum((a_h - baseline) * omega^2) / sum(omega^4)   (least squares)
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
    // Skip this much of each straight before updating the baseline: right
    // after a curve the car is still swinging out of it, and a short straight
    // between two curves would otherwise replace a good baseline with that.
    float baseline_settle_s = 0.3f;
    // Below this mean turn rate the centripetal accel drowns in tilt/vibration
    // (R40 at 20 deg/s is 0.004 g).
    float min_rate_dps = 20.0f;
    float min_curve_s = 0.3f;
    // LEGO R40 = 40 studs = 32 cm, BlueBrixx R56 = 44.8 cm; split between.
    float split_cm = 38.0f;
    // Anything outside is a bad reading (no centripetal signal, a jolt).
    float min_cm = 15.0f, max_cm = 120.0f;
    // Classification (Pipeline). The measured radius reads high on real cars
    // (they lean out in curves: run_004 R40 41 cm / R56 60 cm, run_006 48 / 55),
    // so the absolute split above is only the fallback. When the valid curves
    // of the last pool_window_s spread by more than cluster_ratio (max/min),
    // there are two radii: the lower group is R40, split at the geometric
    // midpoint, and each curve pools with its own group. That also learns a
    // scale factor (measured / true) that moves split_cm for later stretches
    // with only one radius in the window.
    float cluster_ratio = 1.10f;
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
  // The segmenter split the running curve in two (same direction): close the
  // fit so far as one curve and start the next. Call before update().
  void split();

  // Result of the curve that ended most recently (on this or an earlier sample).
  float last_cm() const { return last_cm_; }
  float last_weight() const { return last_w_; }
  bool last_valid() const { return last_valid_; }
  // Turn rate of that curve's steady part: |omega| weighted by omega^2
  // (sum |w|^3 / sum w^2), so the entry/exit ramps hardly count. deg/s.
  float last_rate_dps() const { return last_rate_dps_; }
  // Its speed from the centripetal acceleration, a = v * omega, fitted the
  // same way (sum a |w| / sum w^2), cm/s; 0 without a signal. Reads high
  // by the same factor as the radius (the car leans out).
  float last_speed_cms() const { return last_speed_cms_; }
  // Its centre in time, weighted by |omega|. The car smears a curve out
  // symmetrically (it turns from when its front reaches the curve until its
  // back leaves it), so the centre stays where the curve's middle is and
  // angle / last_rate_dps() is its true duration.
  int64_t last_center_us() const { return last_center_us_; }
  // Running estimate of the curve in progress.
  float live_cm() const;
  bool live_valid() const;

  // For the display: horizontal accel minus the straight's baseline, smoothed
  // (~0.3 s), in g. Along the learned lateral axis (+ = toward a left curve's
  // centre) once known, else its magnitude.
  float side_g() const;
  float baseline_g() const;   // magnitude of the current baseline (tilt/offset), g
  bool axis_known() const { return lat_known(); }

 private:
  bool valid(double cm, double w, int n, float dur_s) const;
  double estimate_cm(int sign) const;
  double lateral(const double* v, int sign) const;  // along the learned axis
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
  float side_[3] = {0, 0, 0};  // smoothed h - base_, for side_g()
  double sa_[3] = {0, 0, 0};  // sum of baseline-corrected horizontal accel * omega^2
  double sw_ = 0;             // sum of omega^2, (rad/s)^2 (validity: rms rate)
  double sw4_ = 0;            // sum of omega^4
  double sv_[3] = {0, 0, 0};  // sum of baseline-corrected horizontal accel * |omega|
  double rw2_ = 0, rw3_ = 0;  // sums of omega^2 / |omega|^3 over every curve sample
  double rw1_ = 0, rtw_ = 0;  // sums of |omega| and (t - curve_t0_) * |omega| (s)
  int64_t straight_t0_ = 0;
  int n_ = 0;
  float last_cm_ = 0, last_w_ = 0;
  bool last_valid_ = false;
  float last_rate_dps_ = 0, last_speed_cms_ = 0;
  int64_t last_center_us_ = 0;
};

}  // namespace tracking
