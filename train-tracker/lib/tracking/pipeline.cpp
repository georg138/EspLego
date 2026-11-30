#include "pipeline.h"

#include <algorithm>
#include <cmath>

namespace tracking {

// Classifies a curve by its accel radius: relative to the other recent
// curves when two radii are present, else against split_cm (scaled by what
// an earlier two-radius stretch taught). See RadiusEstimator::Params.
void Pipeline::pool_radius(Segment& s) {
  if (!s.radius_cm_valid) return;
  const auto& rp = radius.params();
  struct C { float cm, w; };
  C c[kMaxSegments + 1];
  int n = 0;
  // One-piece curves (switch kinks) are too short for a steady fit (run_018:
  // 18-36 cm for R40 kinks), so they are tagged against the split of the
  // longer curves but never set it themselves.
  if (!s.kink) c[n++] = {s.radius_cm, s.radius_weight};
  for (const auto& g : segments_) {
    if (g.type == SegType::STRAIGHT || !g.radius_cm_valid || g.kink) continue;
    if ((s.t_start_us - g.t_start_us) * 1e-6f > rp.pool_window_s) continue;
    c[n++] = {g.radius_cm, g.radius_weight};
  }
  float lo = n ? c[0].cm : 0, hi = lo;
  for (int i = 1; i < n; i++) { lo = std::min(lo, c[i].cm); hi = std::max(hi, c[i].cm); }

  const bool two = n > 0 && lo > 0 && hi / lo >= rp.cluster_ratio;
  const float split = two ? std::sqrt(lo * hi) : rp.split_cm * scale_;
  if (s.kink) {
    s.radius_cm_mean = s.radius_cm;
    s.radius_cm_n = 1;
    s.radius = s.radius_cm < split ? Radius::R40 : Radius::R56;
    s.radius_certain = std::fabs(s.radius_cm / split - 1.0f) > 0.15f;
    if (two) split_cm_now_ = split;
    return;
  }
  const bool low = s.radius_cm < split;
  double sw = 0, sx = 0, lw = 0, lx = 0, hw = 0, hx = 0;
  int m = 0;
  for (int i = 0; i < n; i++) {
    const bool l = c[i].cm < split;
    (l ? lw : hw) += c[i].w;
    (l ? lx : hx) += c[i].w * c[i].cm;
    if (two && l != low) continue;
    sw += c[i].w;
    sx += c[i].w * c[i].cm;
    ++m;
  }
  if (two && lw > 0 && hw > 0)  // both groups seen: how far off the absolute values are
    scale_ = 0.5f * float(lx / lw / 32.0 + hx / hw / 44.8);
  split_cm_now_ = two ? split : rp.split_cm * scale_;
  s.radius_cm_mean = static_cast<float>(sx / sw);
  s.radius_cm_n = m;
  s.radius = (two ? low : s.radius_cm_mean < split) ? Radius::R40 : Radius::R56;
  // one group only: trust it when it is clearly away from the split
  s.radius_certain = two || std::fabs(s.radius_cm_mean / split - 1.0f) > 0.08f;
}

Radius Pipeline::live_radius(bool* certain) const {
  if (radius.live_valid()) {
    if (certain) *certain = true;
    const float split = split_cm_now_ > 0 ? split_cm_now_ : radius.params().split_cm;
    return radius.live_cm() < split ? Radius::R40 : Radius::R56;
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
  split_cm_now_ = 0;
  scale_ = 1.0f;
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
  const uint32_t splits = seg.splits();
  seg.update(s.t_us, rate);
  if (seg.splits() != splits) radius.split();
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
