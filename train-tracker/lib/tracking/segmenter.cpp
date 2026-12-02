#include "segmenter.h"

#include <algorithm>
#include <cmath>

namespace tracking {

void Segmenter::reset() {
  *this = Segmenter(p_);
}

bool Segmenter::pop(Segment& out) {
  if (out_.empty()) return false;
  out = out_.front();
  out_.pop_front();
  return true;
}

Radius Segmenter::classify(float rate, bool* certain) const {
  float lo = rate, hi = rate;
  for (const auto& r : recent_) {
    lo = std::min(lo, r.rate);
    hi = std::max(hi, r.rate);
  }
  if (certain) *certain = false;
  if (lo <= 0 || hi / lo < p_.radius_split_ratio) return Radius::R40;
  if (certain) *certain = true;
  // geometric midpoint splits the two clusters; faster = tighter = R40
  return rate > std::sqrt(lo * hi) ? Radius::R40 : Radius::R56;
}

Radius Segmenter::live_radius(bool* certain) const {
  const float dur = live_duration_s();
  const float rate = dur > 0.05f ? std::fabs(live_angle_deg()) / dur : 0.0f;
  return classify(rate, certain);
}

void Segmenter::emit_straight(int64_t t_end) {
  const float dur = (t_end - straight_t0_) * 1e-6f;
  if (dur < p_.min_straight_s) return;
  Segment s;
  s.type = SegType::STRAIGHT;
  s.duration_s = dur;
  s.t_start_us = straight_t0_;
  out_.push_back(s);
}

void Segmenter::end_curve(int64_t t_end) {
  const float dur = (t_end - start_t_) * 1e-6f;
  const bool ok = confirmed_ && std::fabs(angle_) >= p_.min_angle_deg;
  if (ok) {
    Segment s;
    s.type = angle_ > 0 ? SegType::CURVE_L : SegType::CURVE_R;
    s.angle_deg = angle_;
    s.pieces = std::max(1, static_cast<int>(std::lround(std::fabs(angle_) / kPieceDeg)));
    s.angle_rounded = (angle_ > 0 ? 1 : -1) * s.pieces * kPieceDeg;
    s.duration_s = dur;
    s.mean_rate = dur > 0 ? std::fabs(angle_) / dur : 0;
    s.kink = s.pieces <= p_.kink_max_pieces;
    s.valley_before = valley_pending_;
    s.t_start_us = start_t_;
    s.radius = classify(s.mean_rate, &s.radius_certain);
    out_.push_back(s);
    recent_.push_back({t_end, s.mean_rate});
    while (static_cast<int>(recent_.size()) > p_.radius_window_n) recent_.pop_front();
    straight_t0_ = t_end;
  }
  valley_pending_ = false;
  // else: a bump. The straight simply continues (its start is unchanged).
  state_ = SegType::STRAIGHT;
  confirmed_ = false;
  angle_ = hold_angle_ = ramp_angle_ = 0;
  below_ = false;
  peak_ = 0;
  in_valley_ = false;
}

void Segmenter::update(int64_t t_us, float rate) {
  float d = 0;
  if (!have_t_) {
    have_t_ = true;
    straight_t0_ = t_us;
    ramp_t0_ = t_us;
  } else {
    d = rate * std::min(0.1f, std::max(0.0f, (t_us - last_t_) * 1e-6f));
  }
  last_t_ = t_us;
  const float mag = std::fabs(rate);

  while (!recent_.empty() && (t_us - recent_.front().t_us) * 1e-6f > p_.radius_window_s)
    recent_.pop_front();

  if (state_ == SegType::STRAIGHT) {
    // Track the rise from "quiet" so the angle covered before crossing the
    // enter threshold still counts towards the curve.
    if (mag < p_.curve_exit_dps) {
      ramp_angle_ = 0;
      ramp_t0_ = t_us;
    } else {
      ramp_angle_ += d;
    }
    if (mag >= p_.curve_enter_dps) {
      state_ = rate > 0 ? SegType::CURVE_L : SegType::CURVE_R;
      start_t_ = ramp_t0_;
      angle_ = ramp_angle_;  // already includes this sample
      hold_angle_ = 0;
      below_ = false;
      confirmed_ = false;
    }
    return;
  }

  // in a curve (candidate or confirmed)
  const bool opposite = (rate > 0) != (state_ == SegType::CURVE_L);
  if (mag >= p_.curve_enter_dps && opposite) {
    // direct L<->R flip without a quiet gap: close this one, start the other
    end_curve(t_us);
    state_ = rate > 0 ? SegType::CURVE_L : SegType::CURVE_R;
    start_t_ = t_us;
    angle_ = d;
    return;
  }
  float exit = p_.curve_exit_dps;
  if (confirmed_) {
    const float dur = (t_us - start_t_) * 1e-6f;
    if (dur > 0) exit = std::max(exit, p_.dip_frac * std::fabs(angle_) / dur);
  }
  if (mag < exit || opposite) {
    if (!below_) {
      below_ = true;
      below_since_ = t_us;
      hold_angle_ = 0;
    }
    hold_angle_ += d;
    if ((t_us - below_since_) * 1e-6f >= p_.exit_hold_s) {
      // the curve ended when the rate first dropped; the hold belongs to the straight
      const int64_t t_end = below_since_;
      end_curve(t_end);
      ramp_angle_ = 0;
      ramp_t0_ = t_us;
    }
  } else {
    below_ = false;
    angle_ += hold_angle_ + d;
    hold_angle_ = 0;
  }
  if (state_ != SegType::STRAIGHT && confirmed_ && !opposite) {
    peak_ = std::max(peak_, mag);
    const float live = angle_ + hold_angle_;
    if (mag < p_.valley_frac * peak_) {
      if (!in_valley_ || mag < vmin_) {
        in_valley_ = true;
        vmin_ = mag;
        vmin_t_ = t_us;
        vmin_angle_ = live;
      }
    } else if (in_valley_ && mag > p_.valley_rise * peak_) {
      in_valley_ = false;
      if (std::fabs(vmin_angle_) >= p_.min_angle_deg) {
        const SegType st = state_;
        const float rest = live - vmin_angle_;
        angle_ = vmin_angle_;
        hold_angle_ = 0;
        end_curve(vmin_t_);
        valley_pending_ = true;
        state_ = st;
        start_t_ = vmin_t_;
        angle_ = rest;
        confirmed_ = true;
        peak_ = mag;
        ++splits_;
      }
    }
  }
  if (state_ != SegType::STRAIGHT && !confirmed_ &&
      (t_us - start_t_) * 1e-6f >= p_.min_curve_s && std::fabs(angle_) >= p_.min_angle_deg) {
    confirmed_ = true;
    emit_straight(start_t_);  // the straight before it is now known to be real
  }
}

}  // namespace tracking
