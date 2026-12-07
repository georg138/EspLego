#include "speed_model.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace tracking {

void SpeedModel::reset() {
  w_ = sp_ = sv_ = spp_ = spv_ = 0;
  pmin_ = pmax_ = 0;
  n_ = 0;
  k_ = c_ = 0;
  lag_pct_ = 0;
}

void SpeedModel::learn(float pct, float v_cms) {
  pct = std::fabs(pct);
  if (pct < 1 || !(v_cms > 0)) return;
  const double f = p_.forget;
  w_ = w_ * f + 1;
  sp_ = sp_ * f + pct;
  sv_ = sv_ * f + v_cms;
  spp_ = spp_ * f + double(pct) * pct;
  spv_ = spv_ * f + double(pct) * v_cms;
  // the range of settings, forgetting slowly towards the newest
  if (n_ == 0) pmin_ = pmax_ = pct;
  pmin_ = std::min(pmin_ + 0.1f * (pct - pmin_), pct);
  pmax_ = std::max(pmax_ + 0.1f * (pct - pmax_), pct);
  ++n_;
  fit();
}

void SpeedModel::fit() {
  if (w_ <= 0) return;
  const double mp = sp_ / w_, mv = sv_ / w_;
  const double var = spp_ / w_ - mp * mp, cov = spv_ / w_ - mp * mv;
  if (pmax_ - pmin_ >= p_.min_spread && var > 1.0) {
    k_ = float(cov / var);
    c_ = float(mv - k_ * mp);
    if (k_ > 0) return;
  }
  // one setting (or nonsense): through the origin
  k_ = spp_ > 0 ? float(spv_ / spp_) : 0.0f;
  c_ = 0;
}

float SpeedModel::predict(float pct) const {
  pct = std::fabs(pct);
  if (pct < 0.5f) return 0;
  return std::max(0.0f, k_ * pct + c_);
}

void SpeedModel::step(float dt, float pct) {
  pct = std::fabs(pct);
  lag_pct_ += (pct - lag_pct_) * std::min(1.0f, dt / p_.tau_s);
}

std::string SpeedModel::save() const {
  char b[160];
  snprintf(b, sizeof b, "spd 2 %d %.6g %.6g %.6g %.6g %.6g %.3g %.3g", n_, w_, sp_, sv_, spp_, spv_,
           pmin_, pmax_);
  return b;
}

bool SpeedModel::load(const std::string& s) {
  int ver = 0, n = 0;
  double w, a, b, c, d;
  float lo, hi;
  if (sscanf(s.c_str(), "spd %d %d %lf %lf %lf %lf %lf %f %f", &ver, &n, &w, &a, &b, &c, &d, &lo, &hi) != 9 ||
      ver != 2 || n < 0)  // 1: by the bare setting, before the motor level
    return false;
  n_ = n, w_ = w, sp_ = a, sv_ = b, spp_ = c, spv_ = d, pmin_ = lo, pmax_ = hi;
  fit();
  return true;
}

}  // namespace tracking
