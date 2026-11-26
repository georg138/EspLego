#include "radius_est.h"

#include <algorithm>
#include <cmath>

namespace tracking {
namespace {
constexpr double kG = 9.80665;
constexpr double kDeg = 3.14159265358979 / 180.0;

double norm(const double* v) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }
}  // namespace

// sign: +1 left, -1 right.
double RadiusEstimator::estimate_cm(int sign) const {
  if (sw_ <= 0) return 0;
  double a = norm(sa_);
  if (lat_known()) {
    const double ln = norm(lat_sum_);
    a = sign * (sa_[0] * lat_sum_[0] + sa_[1] * lat_sum_[1] + sa_[2] * lat_sum_[2]) / ln;
  }
  return a * kG / sw_ * 100.0;
}

void RadiusEstimator::reset() { *this = RadiusEstimator(p_); }

bool RadiusEstimator::valid(double cm, double w, int n, float dur_s) const {
  if (n <= 0 || dur_s < p_.min_curve_s || cm < p_.min_cm || cm > p_.max_cm) return false;
  const double rms_dps = std::sqrt(w / n) / kDeg;
  return rms_dps >= p_.min_rate_dps;
}

void RadiusEstimator::finish() {
  const float dur = (last_t_ - curve_t0_) * 1e-6f;
  last_cm_ = static_cast<float>(estimate_cm(curve_sign_));
  last_valid_ = valid(last_cm_, sw_, n_, dur);
  last_w_ = static_cast<float>(sw_ * sw_ / std::max(1, n_));  // ~ signal^2 * samples
  if (last_valid_) {
    // learn the lateral axis, weighted by how much signal this curve carried
    const double an = norm(sa_);
    if (an > 0)
      for (int i = 0; i < 3; i++) lat_sum_[i] += curve_sign_ * sa_[i];
    ++lat_n_;
  }
  for (double& v : sa_) v = 0;
  sw_ = 0;
  n_ = 0;
}

void RadiusEstimator::update(const Sample& s, const float* up, bool stationary, int curve,
                             float rate_dps) {
  float dt = 0.005f;
  if (have_t_) dt = std::min(0.1f, std::max(0.0f, (s.t_us - last_t_) * 1e-6f));
  have_t_ = true;
  last_t_ = s.t_us;

  // A curve ended, or flipped straight into one the other way.
  if (prev_curve_ != 0 && curve != prev_curve_) finish();
  if (curve != 0 && curve != prev_curve_) {
    curve_t0_ = s.t_us;
    curve_sign_ = curve;
  }
  if (curve == 0 && prev_curve_ != 0) base_n_ = 0;  // new straight, new baseline
  prev_curve_ = curve;

  if (!up) return;
  const float a[3] = {s.ax, s.ay, s.az};
  const float dot = a[0] * up[0] + a[1] * up[1] + a[2] * up[2];
  float h[3];
  for (int i = 0; i < 3; i++) h[i] = a[i] - dot * up[i];

  if (curve == 0) {
    if (stationary) {
      // `up` was measured right here, so the horizontal reading is 0 by definition
      for (float& b : base_) b = 0;
      base_n_ = 0;
    } else {
      ++base_n_;
      const float k = std::max(1.0f / base_n_, dt / (p_.baseline_tau_s + dt));
      for (int i = 0; i < 3; i++) base_[i] += k * (h[i] - base_[i]);
    }
    return;
  }
  const double w = rate_dps * kDeg;
  for (int i = 0; i < 3; i++) sa_[i] += h[i] - base_[i];
  sw_ += w * w;
  ++n_;
}

float RadiusEstimator::live_cm() const { return static_cast<float>(estimate_cm(prev_curve_)); }

bool RadiusEstimator::live_valid() const {
  return prev_curve_ != 0 && valid(live_cm(), sw_, n_, (last_t_ - curve_t0_) * 1e-6f);
}

}  // namespace tracking
