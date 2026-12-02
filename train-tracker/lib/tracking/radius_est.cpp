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
double RadiusEstimator::lateral(const double* v, int sign) const {
  if (!lat_known()) return norm(v);
  const double ln = norm(lat_sum_);
  return sign * (v[0] * lat_sum_[0] + v[1] * lat_sum_[1] + v[2] * lat_sum_[2]) / ln;
}

double RadiusEstimator::estimate_cm(int sign) const {
  if (sw4_ <= 0) return 0;
  return lateral(sa_, sign) * kG / sw4_ * 100.0;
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
  last_center_us_ = curve_t0_ + (rw1_ > 0 ? static_cast<int64_t>(rtw_ / rw1_ * 1e6) : 0);
  last_rate_dps_ = rw2_ > 0 ? static_cast<float>(rw3_ / rw2_ / kDeg) : 0.0f;
  last_speed_cms_ = sw_ > 0 && last_valid_ ? static_cast<float>(lateral(sv_, curve_sign_) * kG / sw_ * 100.0) : 0.0f;
  if (last_valid_) {
    // learn the lateral axis, weighted by how much signal this curve carried
    const double an = norm(sa_);
    if (an > 0)
      for (int i = 0; i < 3; i++) lat_sum_[i] += curve_sign_ * sa_[i];
    ++lat_n_;
  }
  for (double& v : sa_) v = 0;
  for (double& v : sv_) v = 0;
  sw_ = sw4_ = 0;
  rw2_ = rw3_ = rw1_ = rtw_ = 0;
  n_ = 0;
}

void RadiusEstimator::split() {
  if (prev_curve_ == 0) return;
  finish();
  curve_t0_ = last_t_;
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
  if (curve == 0 && prev_curve_ != 0) straight_t0_ = s.t_us;
  prev_curve_ = curve;

  if (curve != 0) {
    const double w = std::fabs(rate_dps) * kDeg;
    rw1_ += w;
    rtw_ += (s.t_us - curve_t0_) * 1e-6 * w;
    rw2_ += w * w;
    rw3_ += w * w * w;
  }
  if (!up) return;
  const float a[3] = {s.ax, s.ay, s.az};
  const float dot = a[0] * up[0] + a[1] * up[1] + a[2] * up[2];
  float h[3];
  for (int i = 0; i < 3; i++) h[i] = a[i] - dot * up[i];

  {
    const float k = dt / (0.3f + dt);
    for (int i = 0; i < 3; i++) side_[i] += k * ((h[i] - base_[i]) - side_[i]);
  }

  if (curve == 0) {
    if (stationary) {
      // `up` was measured right here, so the horizontal reading is 0 by definition
      for (float& b : base_) b = 0;
      base_n_ = 0;
    } else if ((s.t_us - straight_t0_) * 1e-6f >= p_.baseline_settle_s) {
      ++base_n_;
      const float k = std::max(1.0f / base_n_, dt / (p_.baseline_tau_s + dt));
      for (int i = 0; i < 3; i++) base_[i] += k * (h[i] - base_[i]);
    }
    return;
  }
  const double w = rate_dps * kDeg;
  // Least-squares fit of a = R * omega^2 through the origin: weights each
  // sample by omega^2, so the entry/exit (little turning, transients) and any
  // straight bit inside the curve hardly count.
  const double w2 = w * w;
  for (int i = 0; i < 3; i++) {
    sa_[i] += (h[i] - base_[i]) * w2;
    sv_[i] += (h[i] - base_[i]) * std::fabs(w);
  }
  sw_ += w2;
  sw4_ += w2 * w2;
  ++n_;
}

float RadiusEstimator::live_cm() const { return static_cast<float>(estimate_cm(prev_curve_)); }

bool RadiusEstimator::live_valid() const {
  return prev_curve_ != 0 && valid(live_cm(), sw_, n_, (last_t_ - curve_t0_) * 1e-6f);
}

float RadiusEstimator::side_g() const {
  const double v[3] = {side_[0], side_[1], side_[2]};
  if (!lat_known()) return static_cast<float>(norm(v));
  const double ln = norm(lat_sum_);
  if (ln <= 0) return static_cast<float>(norm(v));
  return static_cast<float>((v[0] * lat_sum_[0] + v[1] * lat_sum_[1] + v[2] * lat_sum_[2]) / ln);
}

float RadiusEstimator::baseline_g() const {
  const double v[3] = {base_[0], base_[1], base_[2]};
  return static_cast<float>(norm(v));
}

}  // namespace tracking
