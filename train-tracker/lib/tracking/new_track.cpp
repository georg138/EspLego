#include "new_track.h"

#include <algorithm>
#include <cmath>

namespace tracking {
namespace {
constexpr float kRad = 3.14159265f / 180.0f;
float wrap180(float a) {
  a = std::fmod(a + 180.0f, 360.0f);
  if (a < 0) a += 360.0f;
  return a - 180.0f;
}
}  // namespace

void NewTrack::reset() {
  trails_.clear();
  st_ = NONE;
  x_ = y_ = h_ = off_ = 0;
  since_pt_ = err_ = lerr_ = sync_for_ = near_run_ = fs_ = 0;
  last_known_ = false;
  loop_ = -1;
}

void NewTrack::lose() {
  if (st_ == NEW) end_trail();
  st_ = NONE;
  loop_ = -1;
  since_pt_ = err_ = lerr_ = sync_for_ = near_run_ = 0;
  last_known_ = false;
}

bool NewTrack::pose(float* x, float* y, float* hdg) const {
  if (st_ == NONE) return false;
  *x = x_;
  *y = y_;
  *hdg = h_;
  return true;
}

void NewTrack::start_trail(uint8_t kind, const GraphLocator& g) {
  if (int(trails_.size()) >= p_.max_trails) trails_.erase(trails_.begin());
  loop_ = -1;
  trails_.push_back(Trail());
  since_pt_ = near_run_ = err_ = 0;
  st_ = NEW;
  add_point(kind, g);
}

void NewTrack::end_trail() {
  if (!trails_.empty() && !trails_.back().closed && trails_.back().new_cm < p_.min_new_cm)
    trails_.pop_back();
}

void NewTrack::add_point(uint8_t kind, const GraphLocator& g) {
  Trail& t = trails_.back();
  if (int(t.pts.size()) >= p_.max_pts) return;
  Pt q{x_, y_, h_, kind, g.near_track(x_, y_, h_, p_.known_cm, p_.known_deg)};
  // round to its own start again: an unknown loop, complete
  const int skip = int(p_.close_after_cm / p_.step_cm);
  for (int i = 0; i + skip < int(t.pts.size()); i++) {
    const Pt& o = t.pts[i];
    if (!o.known && std::hypot(o.x - q.x, o.y - q.y) < p_.close_cm &&
        std::fabs(wrap180(o.h - q.h)) < p_.close_deg) {
      t.closed = true;
      t.loop_from = i;
      fs_ = float(t.pts.size() - 1);
      err_ = 0;
      st_ = LOOP;
      loop_ = int(trails_.size()) - 1;
      return;
    }
  }
  last_known_ = q.known;
  if (!q.known && !t.pts.empty()) t.new_cm += p_.step_cm;
  t.pts.push_back(q);
}

// KNOWN: back onto the nearest track running this way (sideways only; along
// it the speed moves the pose), in curves moved along by the heading.
bool NewTrack::hold(const GraphLocator& g, float dt, float heading) {
  float px, py, ph, k;
  if (!g.nearest(x_, y_, h_, p_.hold_cm, p_.hold_deg, &px, &py, &ph, &k)) return false;
  const float c = std::cos(ph * kRad), s = std::sin(ph * kRad);
  float along = (x_ - px) * c + (y_ - py) * s;
  const float e = wrap180(heading - off_ - ph);
  if (std::fabs(k) > p_.curve_deg_cm) {
    const float lim = p_.max_slide_cms * dt;
    along += std::max(-lim, std::min(lim, p_.pos_gain * dt * e / k));
  }
  x_ = px + along * c;
  y_ = py + along * s;
  err_ += (e - err_) * std::min(1.0f, dt / p_.agree_tau_s);
  return std::fabs(err_) < p_.agree_deg;
}

// LOOP: the position along the trail's loop (fs_) advances with the speed;
// in its curves the heading difference moves it, on its straights it sets
// the heading offset.
bool NewTrack::follow(const Trail& t, float dt, float heading, float d) {
  const int n = int(t.pts.size()), L = n - t.loop_from;
  if (L < 3) return false;
  auto wrap_i = [&](float f) {
    f = std::fmod(f - t.loop_from, float(L));
    if (f < 0) f += L;
    return f + t.loop_from;
  };
  fs_ = wrap_i(fs_ + d / p_.step_cm);
  int i = int(fs_);
  int j = i + 1 < n ? i + 1 : t.loop_from;
  float u = fs_ - i;
  const float dh = wrap180(t.pts[j].h - t.pts[i].h);
  const float e = wrap180(heading - off_ - (t.pts[i].h + u * dh));
  const float k = dh / p_.step_cm;  // deg/cm
  if (std::fabs(k) > p_.curve_deg_cm) {
    const float lim = p_.max_slide_cms * dt;
    const float ds = std::max(-lim, std::min(lim, p_.pos_gain * dt * e / k));
    fs_ = wrap_i(fs_ + ds / p_.step_cm);
  } else {
    off_ += p_.loop_offset_gain * dt * e;
  }
  err_ += (e - err_) * std::min(1.0f, dt / p_.agree_tau_s);
  if (std::fabs(err_) > p_.agree_deg) return false;
  i = int(fs_);
  j = i + 1 < n ? i + 1 : t.loop_from;
  u = fs_ - i;
  x_ = t.pts[i].x + u * (t.pts[j].x - t.pts[i].x);
  y_ = t.pts[i].y + u * (t.pts[j].y - t.pts[i].y);
  return true;
}

bool NewTrack::enter_loop(int skip, float near_cm) {
  float best = near_cm * near_cm;
  int bt = -1, bi = 0;
  for (int ti = 0; ti < int(trails_.size()); ti++) {
    const Trail& t = trails_[ti];
    if (ti == skip || !t.closed) continue;
    for (int i = t.loop_from; i < int(t.pts.size()); i++) {
      const Pt& q = t.pts[i];
      const float d2 = (q.x - x_) * (q.x - x_) + (q.y - y_) * (q.y - y_);
      if (d2 < best && std::fabs(wrap180(q.h - h_)) < p_.hold_deg) {
        best = d2;
        bt = ti;
        bi = i;
      }
    }
  }
  if (bt < 0) return false;
  st_ = LOOP;
  loop_ = bt;
  fs_ = float(bi);
  err_ = near_run_ = 0;
  return true;
}

bool NewTrack::enter_known(const GraphLocator& g, float near_cm) {
  float px, py, ph, k;
  if (!g.nearest(x_, y_, h_, near_cm, p_.hold_deg, &px, &py, &ph, &k)) return false;
  st_ = KNOWN;
  loop_ = -1;
  err_ = near_run_ = 0;
  return true;
}

void NewTrack::update(float dt, float heading, float curve_speed, uint8_t kind, bool moving,
                      const GraphLocator& g) {
  // the locator: sure, and the gyro agrees with the track's heading there
  // (smoothed: curve entries lag)
  bool agree = false;
  float bx = 0, by = 0, bh = 0;
  if (g.sure() && g.best(&bx, &by, &bh)) {
    const float e = wrap180(heading - g.best_offset() - bh);
    lerr_ = sync_for_ > 0 || st_ == NONE ? lerr_ + (e - lerr_) * std::min(1.0f, dt / p_.agree_tau_s) : e;
    agree = std::fabs(lerr_) < p_.agree_deg;
    // ...and it runs the way we do: its heading offset can absorb a half
    // turn (the track driven backwards fits the gyro too: back at the figure
    // 8's junction from the other loop, run 26), but the train cannot turn
    // round, so ours knows the way it travels
    if (st_ != NONE && std::fabs(wrap180(g.best_offset() - off_)) > p_.same_way_deg) agree = false;
  }
  const bool near = std::hypot(bx - x_, by - y_) < p_.sync_cm;
  sync_for_ = agree ? sync_for_ + dt : 0;
  // take the locator's pose: at the start; when it is near ours (also back
  // from new track); or when it has been sure for long anywhere
  if (agree && (st_ == NONE || near || sync_for_ > p_.resync_s)) {
    if (st_ == NEW || st_ == LOOP) end_trail();
    st_ = KNOWN;
    x_ = bx;
    y_ = by;
    h_ = bh;
    off_ = g.best_offset();
    err_ = 0;
    return;
  }
  if (st_ == NONE || !moving) return;

  const float v = (curve_speed > 0 ? curve_speed : p_.default_speed) *
                  (kind == TrackGraph::STRAIGHT ? p_.straight_factor : 1.0f);
  const float d = v * dt;
  h_ = heading - off_;
  if (st_ == LOOP) {
    if (follow(trails_[loop_], dt, heading, d)) return;
    // left the loop: onto known track, another loop, or new track
    const int was = loop_;
    if (!enter_known(g, p_.hold_cm) && !enter_loop(was, p_.hold_cm)) start_trail(kind, g);
    return;
  }
  x_ += std::cos(h_ * kRad) * d;
  y_ += std::sin(h_ * kRad) * d;
  if (st_ == KNOWN) {
    if (hold(g, dt, heading)) return;
    if (!enter_loop(-1, p_.hold_cm)) start_trail(kind, g);  // left the known track
    return;
  }
  // NEW: back on known track, or on a loop drawn before?
  float px, py, ph, k;
  bool on_loop = false;
  if (g.nearest(x_, y_, h_, p_.rejoin_near_cm, p_.rejoin_deg, &px, &py, &ph, &k)) {
    near_run_ += d;
  } else {
    const float hd = h_;
    const float sx = x_, sy = y_;
    const State was = st_;
    const int lw = loop_;
    const float fw = fs_;
    on_loop = enter_loop(int(trails_.size()) - 1, p_.rejoin_near_cm);
    // only a test here: restore
    st_ = was;
    loop_ = lw;
    fs_ = fw;
    x_ = sx;
    y_ = sy;
    h_ = hd;
    near_run_ = on_loop ? near_run_ + d : 0;
  }
  if (near_run_ >= p_.rejoin_cm) {
    end_trail();
    if (!enter_known(g, p_.rejoin_near_cm) && !enter_loop(int(trails_.size()) - 1, p_.rejoin_near_cm)) {
      st_ = KNOWN;
      err_ = 0;
    }
    return;
  }
  since_pt_ += d;
  if (since_pt_ >= p_.step_cm) {
    since_pt_ -= p_.step_cm;
    add_point(kind, g);
    if (st_ == NEW && trails_.back().new_cm > p_.give_up_cm) {  // lost: start over
      trails_.pop_back();
      st_ = NONE;
    }
  }
}

void NewTrack::recheck(const GraphLocator& g) {
  const int cur = st_ == LOOP ? loop_ : (st_ == NEW ? int(trails_.size()) - 1 : -1);
  bool cur_gone = false;
  for (int i = 0, orig = 0; i < int(trails_.size()); orig++) {
    Trail& t = trails_[i];
    int n_new = 0, n_cov = 0;
    for (const Pt& q : t.pts) {
      if (q.known) continue;
      ++n_new;
      n_cov += g.near_track(q.x, q.y, q.h, p_.covered_cm, p_.known_deg);
    }
    t.new_cm = 0;
    for (size_t j = 0; j < t.pts.size(); j++) {
      Pt& q = t.pts[j];
      q.known = g.near_track(q.x, q.y, q.h, p_.known_cm, p_.known_deg);
      if (!q.known && j > 0) t.new_cm += p_.step_cm;
    }
    const bool covered = n_new > 0 && n_cov >= p_.covered_share * n_new;
    const bool is_cur = orig == cur;
    if (covered || (!is_cur && t.new_cm < p_.min_new_cm)) {
      trails_.erase(trails_.begin() + i);
      if (is_cur) cur_gone = true;
      else if (st_ == LOOP && loop_ > i) --loop_;
    } else {
      ++i;
    }
  }
  // the train was on that trail: it is on the graph's track now
  if (cur_gone) {
    st_ = KNOWN;
    loop_ = -1;
    err_ = 0;
  }
}

}  // namespace tracking
