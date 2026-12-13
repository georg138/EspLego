#include "node_core.h"

#include <cmath>

namespace node {

void ImuBatcher::begin(uint8_t node, uint8_t boot, float gyro_dps_lsb, float accel_g_lsb) {
  *this = ImuBatcher();
  head_.node = node;
  head_.boot = boot;
  head_.gyro_dps_lsb = gyro_dps_lsb;
  head_.accel_g_lsb = accel_g_lsb;
}

bool ImuBatcher::add(const trainlink::ImuSample& s, trainlink::Imu* pkt) {
  cur_[n_cur_++] = s;
  if (n_cur_ < trainlink::kImuBatch) return false;
  *pkt = head_;
  pkt->seq = seq_++;
  pkt->n_prev = uint8_t(n_prev_);
  pkt->n_cur = uint8_t(n_cur_);
  for (int i = 0; i < n_prev_; i++) pkt->prev[i] = prev_[i];
  for (int i = 0; i < n_cur_; i++) pkt->cur[i] = cur_[i];
  for (int i = 0; i < n_cur_; i++) prev_[i] = cur_[i];
  n_prev_ = n_cur_;
  n_cur_ = 0;
  return true;
}

void StillCal::add(const float g[3], const float a[3]) {
  if (done_) return;
  const float m = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  for (int i = 0; i < 3; i++) {
    sg_[i] += g[i];
    sa_[i] += a[i];
  }
  sg2_ += double(g[0]) * g[0] + double(g[1]) * g[1] + double(g[2]) * g[2];
  sm_ += m;
  sm2_ += double(m) * m;
  if (++n_ < window_) return;
  const double n = n_;
  const double m_mean = sm_ / n;
  const double m_std = std::sqrt(std::fmax(0.0, sm2_ / n - m_mean * m_mean));
  double mean2 = 0;
  for (int i = 0; i < 3; i++) mean2 += (sg_[i] / n) * (sg_[i] / n);
  const double g_std = std::sqrt(std::fmax(0.0, (sg2_ / n - mean2) / 3.0));  // per axis, about
  // the limits of YawFilter::Params
  const bool ok = m_std < 0.015 && g_std < 1.0 && std::sqrt(mean2) < 6.0 && m_mean > 0.5;
  if (ok) {
    float len = 0;
    for (int i = 0; i < 3; i++) {
      bias_[i] = float(sg_[i] / n);
      up_[i] = float(sa_[i] / n);
      len += up_[i] * up_[i];
    }
    len = std::sqrt(len);
    for (int i = 0; i < 3; i++) up_[i] /= len;
    done_ = true;
  } else {
    ++rejected_;
  }
  n_ = 0;
  sg2_ = sm_ = sm2_ = 0;
  for (int i = 0; i < 3; i++) sg_[i] = sa_[i] = 0;
}

void MotionWatch::add(uint32_t t_ms, const float g[3], const float a[3]) {
  constexpr float kGyroDps = 3.0f, kAccelG = 0.03f;
  const float m = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  bool moving = std::fabs(m - 1.0f) > kAccelG;
  for (int i = 0; i < 3; i++) moving |= std::fabs(g[i] - bias_[i]) > kGyroDps;
  if (moving) last_motion_ms_ = t_ms;
}

int16_t to_counts(float v, float lsb) {
  const float c = std::round(v / lsb);
  return int16_t(c > 32767.0f ? 32767.0f : (c < -32768.0f ? -32768.0f : c));
}

}  // namespace node
