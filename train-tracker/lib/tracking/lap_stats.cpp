#include "lap_stats.h"

#include <cmath>
#include <cstdio>

namespace tracking {

void LapStats::reset() {
  const Mode m = mode_;
  const int e = expected_;
  *this = LapStats();
  mode_ = m;
  expected_ = e;
}

void LapStats::on_segment(const Segment& s) {
  char buf[16];
  if (s.type == SegType::STRAIGHT) {
    // adjacent straights (a rejected bump between them) read as one
    if (cur_seq_.empty() || cur_seq_.back() != 'S') {
      if (!cur_seq_.empty()) cur_seq_ += ' ';
      cur_seq_ += 'S';
    }
    return;
  }
  // suffixes: k = possible switch kink, w = wide (R56)
  std::snprintf(buf, sizeof buf, "%c%d%s%s", s.type == SegType::CURVE_L ? 'L' : 'R',
                s.pieces, s.kink ? "k" : "",
                (s.radius_certain && s.radius == Radius::R56) ? "w" : "");
  if (!cur_seq_.empty()) cur_seq_ += ' ';
  cur_seq_ += buf;
  if (s.kink) ++cur_kinks_;
  seg_raw_sum_ += s.angle_deg;
  seg_round_sum_ += s.angle_rounded;
  if (pending_close_) close_lap(last_heading_, last_t_);
}

void LapStats::on_heading(float heading_deg, int64_t t_us, bool in_curve) {
  last_heading_ = heading_deg;
  last_t_ = t_us;
  if (!started_ && mode_ == Mode::AUTO) {
    started_ = true;
    lap_start_heading_ = heading_deg;
    lap_start_t_ = t_us;
  }
  if (mode_ == Mode::AUTO && !pending_close_ &&
      std::fabs(heading_deg - lap_start_heading_) >= 360.0f) {
    if (in_curve) pending_close_ = true;
    else close_lap(heading_deg, t_us);
  }
}

void LapStats::mark(float heading_deg, int64_t t_us) {
  if (!started_) {  // first mark only defines the start of lap 1
    started_ = true;
    lap_start_heading_ = heading_deg;
    lap_start_t_ = t_us;
    cur_seq_.clear();
    cur_kinks_ = 0;
    seg_raw_sum_ = seg_round_sum_ = 0;
    return;
  }
  close_lap(heading_deg, t_us);
}

void LapStats::close_lap(float heading_deg, int64_t t_us) {
  pending_close_ = false;
  LapResult r;
  r.index = ++laps_;
  r.sequence = cur_seq_;
  r.heading_deg = heading_deg - lap_start_heading_;
  if (mode_ == Mode::AUTO) {
    // The lap ends where the heading hits 360 by construction, so that error
    // is always ~0. Report how far the pieces' angles are from whole pieces
    // instead: sum of raw segment angles vs. their 22.5-deg-rounded sum.
    r.heading_error_deg = std::fabs(seg_raw_sum_ - seg_round_sum_);
  } else {
    r.heading_error_deg =
        std::fabs(r.heading_deg - 360.0f * std::round(r.heading_deg / 360.0f));
  }
  r.kinks = cur_kinks_;
  r.duration_s = (t_us - lap_start_t_) * 1e-6f;
  history_.push_back(r);
  if (history_.size() > 50) history_.erase(history_.begin());

  det_total_ += cur_kinks_;
  exp_total_ += expected_;
  hit_total_ += cur_kinks_ < expected_ ? cur_kinks_ : expected_;
  err_sum_ += r.heading_error_deg;

  lap_start_heading_ = heading_deg;
  lap_start_t_ = t_us;
  cur_seq_.clear();
  cur_kinks_ = 0;
  seg_raw_sum_ = seg_round_sum_ = 0;
}

float LapStats::kink_rate_pct() const {
  return exp_total_ > 0 ? 100.0f * hit_total_ / exp_total_ : -1.0f;
}

float LapStats::mean_heading_error_deg() const {
  return laps_ > 0 ? static_cast<float>(err_sum_ / laps_) : 0.0f;
}

}  // namespace tracking
