#include "pipeline.h"

#include <cmath>

namespace tracking {

// Weighted mean of this curve's accel radius and those of recent curves at a
// similar turn rate; one curve alone is noisy at low speed.
void Pipeline::pool_radius(Segment& s) const {
  if (!s.radius_cm_valid) return;
  const auto& rp = radius.params();
  double sw = s.radius_weight, sx = s.radius_weight * s.radius_cm;
  int n = 1;
  for (const auto& g : segments_) {
    if (g.type == SegType::STRAIGHT || !g.radius_cm_valid) continue;
    if ((s.t_start_us - g.t_start_us) * 1e-6f > rp.pool_window_s) continue;
    if (std::fabs(g.mean_rate / s.mean_rate - 1.0f) > rp.pool_rate_tol) continue;
    sw += g.radius_weight;
    sx += g.radius_weight * g.radius_cm;
    ++n;
  }
  s.radius_cm_mean = static_cast<float>(sx / sw);
  s.radius_cm_n = n;
  s.radius = s.radius_cm_mean < rp.split_cm ? Radius::R40 : Radius::R56;
  s.radius_certain = true;
}

Radius Pipeline::live_radius(bool* certain) const {
  if (radius.live_valid()) {
    if (certain) *certain = true;
    return radius.live_cm() < radius.params().split_cm ? Radius::R40 : Radius::R56;
  }
  return seg.live_radius(certain);
}

void Pipeline::reset() {
  yaw.reset();
  seg.reset();
  radius.reset();
  laps.reset();
  segments_.clear();
  seg_total_ = n_ = 0;
  last_t_us_ = 0;
  hist_head_ = hist_n_ = 0;
  for (float& h : hist_) h = 0;
  bin_sum_ = 0;
  bin_cnt_ = 0;
  bin_t0_ = 0;
}

void Pipeline::feed(const Sample& s) {
  last_t_us_ = s.t_us;
  if (n_++ == 0) bin_t0_ = s.t_us;

  yaw.update(s);
  const float rate = yaw.yaw_rate_dps();
  seg.update(s.t_us, rate);
  const SegType st = seg.state();
  radius.update(s, yaw.up(), yaw.stationary(),
                st == SegType::STRAIGHT ? 0 : (st == SegType::CURVE_L ? 1 : -1),
                yaw.yaw_rate_raw_dps());

  Segment out;
  while (seg.pop(out)) {
    if (out.type != SegType::STRAIGHT) {
      // the curve was closed on this sample, so radius.last_*() belongs to it
      out.radius_cm = radius.last_cm();
      out.radius_cm_valid = radius.last_valid();
      out.radius_weight = radius.last_weight();
      pool_radius(out);
    }
    segments_.push_back(out);
    if (segments_.size() > kMaxSegments) segments_.pop_front();
    ++seg_total_;
    laps.on_segment(out);
  }
  laps.on_heading(yaw.heading_deg(), s.t_us, seg.state() != SegType::STRAIGHT);

  bin_sum_ += rate;
  ++bin_cnt_;
  if ((s.t_us - bin_t0_) * 1e-6f >= kHistBinS) {
    hist_[hist_head_] = bin_sum_ / bin_cnt_;
    hist_head_ = (hist_head_ + 1) % kHistN;
    if (hist_n_ < kHistN) ++hist_n_;
    bin_t0_ = s.t_us;
    bin_sum_ = 0;
    bin_cnt_ = 0;
  }
}

}  // namespace tracking
