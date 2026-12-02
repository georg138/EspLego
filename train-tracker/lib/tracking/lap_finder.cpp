#include "lap_finder.h"

#include <cmath>
#include <cstdio>

namespace tracking {

bool LapFinder::same(const Curve& a, const Curve& b) {
  // Not the R40/R56 tag: single curves' accel radius scatters by 10-30 %, so
  // in a layout of one radius the tags flip between laps. The map decides
  // the radius per lap position from all laps instead.
  return a.type == b.type && a.pieces == b.pieces && a.kink == b.kink;
}

bool LapFinder::repeats_at(int p) const {
  const int n = static_cast<int>(c_.size());
  if (2 * p > n) return false;
  for (int i = 0; i < p; i++)
    if (!same(c_[n - 1 - i], c_[n - 1 - p - i])) return false;
  return true;
}

float LapFinder::sum_last(int p) const {
  const int n = static_cast<int>(c_.size());
  float s = 0;
  for (int i = n - p; i < n; i++) s += c_[i].angle_deg;
  return s;
}

void LapFinder::search() {
  const int n = static_cast<int>(c_.size());
  for (int p = 1; 2 * p <= n; p++) {
    if (!repeats_at(p)) continue;
    const float sum = sum_last(p);
    const int k = static_cast<int>(std::lround(sum / 360.0f));
    if (std::fabs(sum - 360.0f * k) > p_.tol_deg) continue;
    // a lap that turns 0 deg needs some curves, or any L/R pair would do
    if (k == 0 && p < 4) continue;
    period_ = p;
    turns_ = k;
    repeats_ = 2;
    since_ = 0;
    ++laps_;
    last_lap_deg_ = sum;
    return;
  }
}

void LapFinder::on_curve(const Segment& s) {
  Curve c{s.type, s.pieces, s.kink, s.radius_certain && s.radius == Radius::R56,
          s.radius_certain, s.angle_deg, s.mean_rate, s.valley_before, s.t_start_us,
          s.t_start_us + static_cast<int64_t>(s.duration_s * 1e6f), s.rate_steady_dps,
          s.speed_accel_cms, s.radius_cm_valid ? s.radius_cm : 0.0f, s.center_us};
  c_.push_back(c);
  while (static_cast<int>(c_.size()) > p_.max_curves) c_.pop_front();

  if (period_ > 0) {
    const int n = static_cast<int>(c_.size());
    if (n > period_ && same(c_[n - 1], c_[n - 1 - period_])) {
      if (++since_ == period_) {  // another whole lap matched
        since_ = 0;
        ++repeats_;
        ++laps_;
        last_lap_deg_ = sum_last(period_);
      }
      return;
    }
    // something else was driven (switch thrown, track changed): start over,
    // keeping only the curves since the change
    period_ = repeats_ = turns_ = since_ = 0;
    c_.erase(c_.begin(), c_.end() - 1);
    return;
  }
  search();
}

int LapFinder::laps_kept() const {
  if (period_ <= 0) return 0;
  return (static_cast<int>(c_.size()) - since_) / period_;
}

const LapFinder::Curve* LapFinder::lap_curve(int j, int back) const {
  if (period_ <= 0 || j < 0 || j >= period_ || back < 0) return nullptr;
  const int idx = static_cast<int>(c_.size()) - since_ - period_ * (back + 1) + j;
  return idx >= 0 ? &c_[idx] : nullptr;
}

const LapFinder::Curve* LapFinder::before(int j, int back) const {
  if (period_ <= 0 || j < 0 || j >= period_ || back < 0) return nullptr;
  const int idx = static_cast<int>(c_.size()) - since_ - period_ * (back + 1) + j - 1;
  return idx >= 0 ? &c_[idx] : nullptr;
}

int LapFinder::phase() const {
  if (period_ <= 0) return -1;
  return (since_ + period_ - 1) % period_;
}

std::string LapFinder::sequence() const {
  std::string out;
  if (period_ <= 0) return out;
  // the most recent full lap, ending with the newest curve that closed one
  const int n = static_cast<int>(c_.size());
  const int end = n - since_;
  char b[16];
  for (int i = end - period_; i < end; i++) {
    const Curve& c = c_[i];
    std::snprintf(b, sizeof b, "%c%d%s%s", c.type == SegType::CURVE_L ? 'L' : 'R', c.pieces,
                  c.kink ? "k" : "", c.wide ? "w" : "");
    if (!out.empty()) out += ' ';
    out += b;
  }
  return out;
}

}  // namespace tracking
