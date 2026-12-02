#include "yaw_filter.h"

#include <algorithm>
#include <cmath>

namespace tracking {

void YawFilter::reset() {
  const float k = scale_;
  *this = YawFilter(p_);
  scale_ = k;
}

void YawFilter::restart_block(int64_t t_us) {
  block_t0_ = t_us;
  n_ = 0;
  sm_ = sm2_ = sg2_ = 0;
  for (int i = 0; i < 3; i++) sg_[i] = sa_[i] = 0;
  progress_ = 0;
}

void YawFilter::finish_block() {
  if (n_ < 10) return;
  const double inv = 1.0 / n_;
  const double mm = sm_ * inv;
  const double var_a = std::max(0.0, sm2_ * inv - mm * mm);
  double gm[3], gmag2 = 0;
  for (int i = 0; i < 3; i++) {
    gm[i] = sg_[i] * inv;
    gmag2 += gm[i] * gm[i];
  }
  const double var_g = std::max(0.0, sg2_ * inv - gmag2);

  const bool still = std::sqrt(var_a) < p_.still_accel_std_g &&
                     std::sqrt(var_g) < p_.still_gyro_std_dps &&
                     std::sqrt(gmag2) < p_.still_gyro_mean_dps;
  stationary_ = still;
  if (!still) return;

  for (int i = 0; i < 3; i++) bias_[i] = static_cast<float>(gm[i]);
  // Yaw axis = the one most aligned with gravity. The accelerometer reads
  // +1 g along "up", so its sign tells which way positive rotation goes
  // (right-hand rule about up = counter-clockwise from above).
  int best = 2;
  for (int i = 0; i < 3; i++)
    if (std::fabs(sa_[i]) > std::fabs(sa_[best])) best = i;
  axis_ = best;
  sign_ = sa_[best] >= 0 ? 1 : -1;
  const double am = std::sqrt(sa_[0] * sa_[0] + sa_[1] * sa_[1] + sa_[2] * sa_[2]);
  if (am > 0)
    for (int i = 0; i < 3; i++) up_[i] = static_cast<float>(sa_[i] / am);
  calibrated_ = true;
}

void YawFilter::set_calibration(const float bias[3], const float up[3]) {
  int best = 2;
  for (int i = 0; i < 3; i++) {
    bias_[i] = bias[i];
    up_[i] = up[i];
    if (std::fabs(up[i]) > std::fabs(up[best])) best = i;
  }
  axis_ = best;
  sign_ = up[best] >= 0 ? 1 : -1;
  calibrated_ = true;
}

void YawFilter::update(const Sample& s) {
  float dt = 0.005f;
  if (have_last_) {
    dt = static_cast<float>(s.t_us - last_t_) * 1e-6f;
    if (dt < 0) dt = 0;
    dt = std::min(dt, p_.max_dt_s);
  } else {
    restart_block(s.t_us);
  }
  last_t_ = s.t_us;
  have_last_ = true;

  const float g[3] = {s.gx, s.gy, s.gz};
  const float a[3] = {s.ax, s.ay, s.az};
  const float amag = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);

  // --- stationary detection (1 s blocks) ---
  ++n_;
  sm_ += amag;
  sm2_ += double(amag) * amag;
  for (int i = 0; i < 3; i++) {
    sg_[i] += g[i];
    sg2_ += double(g[i]) * g[i];
    sa_[i] += a[i];
  }
  const float elapsed = static_cast<float>(s.t_us - block_t0_) * 1e-6f;
  progress_ = std::min(1.0f, elapsed / p_.still_window_s);

  // --- yaw rate with the current estimate ---
  const float raw = sign_ * (g[axis_] - bias_[axis_]);
  if (stationary_ && std::fabs(raw) > p_.still_break_dps) {
    stationary_ = false;
    restart_block(s.t_us);
  } else if (elapsed >= p_.still_window_s) {
    finish_block();
    restart_block(s.t_us);
  }

  // While parked, hold heading and output exactly 0 instead of integrating
  // noise; a bias estimate good to 0.05 deg/s would still drift 3 deg/min.
  // Until the first calibration the bias is unknown, so nothing is integrated.
  const bool hold = stationary_ || !calibrated_ || std::fabs(raw) < p_.deadband_dps;
  const float rate = hold ? 0.0f : raw * scale_;
  rate_raw_ = rate;
  heading_ += rate * dt;
  const float alpha = dt / (p_.lp_tau_s + dt);
  rate_smooth_ += alpha * (rate - rate_smooth_);
}

}  // namespace tracking
