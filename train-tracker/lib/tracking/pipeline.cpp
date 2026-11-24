#include "pipeline.h"

namespace tracking {

void Pipeline::reset() {
  yaw.reset();
  seg.reset();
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

  Segment out;
  while (seg.pop(out)) {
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
