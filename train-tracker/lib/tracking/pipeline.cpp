#include "pipeline.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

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

// A closed lap turns by exactly k x 360 deg, so what the gyro measured over it
// gives its scale error (the BMI270 is specified to +-1 %, runs 16/17 read
// 361-362 deg per lap). Only small corrections are believed; a wrong lap
// would be far off.
void Pipeline::learn_scale() {
  const int k = lapfind.turns();
  const float got = std::fabs(lapfind.last_lap_deg());
  if (k == 0 || got <= 0) return;
  const float ratio = 360.0f * std::abs(k) / got;
  const float target = yaw.scale() * ratio;
  // A lap read wrong (a curve missed or doubled) is >= 6 % off. Checked on
  // the gyro's own reading, not on the scale now: checked against the scale
  // now, a scale 2 % off rejected every lap and could never come back (the
  // CoreS3 at 0.975 instead of 0.995 misread the figure 8's curves).
  if (target < 0.97f || target > 1.03f) return;
  ++scale_laps_;
  // half of the first lap's correction, later ones averaged in
  const float w = scale_laps_ <= 1 ? 0.5f : 0.25f;
  float k_new = yaw.scale() + w * (target - yaw.scale());
  k_new = std::min(1.03f, std::max(0.97f, k_new));
  yaw.set_scale(k_new);
}

bool Pipeline::train_on_map(float* x, float* y, float* hdg) const {
  if (!map.valid() || !lapfind.found()) return false;
  return place_on(map, lapfind.phase(), x, y, hdg);
}

bool Pipeline::train_on_route(float* x, float* y, float* hdg) const {
  if (loc_route_ < 0 || loc_route_ >= int(layout.routes().size())) return false;
  return place_on(layout.routes()[loc_route_].map, loc_curve_, x, y, hdg);
}

// The train on map m, whose curve `ph` (lap order) was the newest one driven.
bool Pipeline::place_on(const TrackMap& map, int ph, float* x, float* y, float* hdg) const {
  int p = 0;
  while (map.curve_elem(p) >= 0) ++p;
  if (p == 0 || ph < 0) return false;
  const int next = (ph + 1) % p;
  const SegType st = seg.state();
  if (st != SegType::STRAIGHT) {
    // in the next curve of the lap, as far as its angle so far
    const int ce = map.curve_elem(next);
    const TrackMap::Elem& e = map.elems()[ce];
    if ((st == SegType::CURVE_L) != (e.turn_deg > 0)) return false;
    map.point_at(ce, std::fabs(seg.live_angle_deg()) / std::fabs(e.turn_deg), x, y, hdg);
    return true;
  }
  // on the straight after the newest curve: distance from its speed
  const int se = map.straight_before(next);
  const LapFinder::Curve* nw = recent_.empty() ? nullptr : &recent_.back();
  if (se < 0 || map.elems()[se].len_cm <= 0 || !nw) {
    map.point_at(map.curve_elem(ph), 1.0f, x, y, hdg);
    return true;
  }
  const TrackMap::Elem& s = map.elems()[se];
  const float d = (last_t_us_ - nw->t1_us) * 1e-6f * s.speed_cms;
  map.point_at(se, d / s.len_cm, x, y, hdg);
  return true;
}

// Match the curves driven most recently against every known route (cyclic,
// backwards from the newest): the route and place with the longest match is
// where the train is. A switch shows within a curve or two (both diverging
// ~59 deg, one ~30, none), so after a route change the train is found again
// long before that route repeats as a lap. Needs a match of at least
// kMinMatch curves; equally long matches must be at the same place (routes
// sharing track) or it stays unknown.
void Pipeline::locate() {
  constexpr int kMinMatch = 3, kMaxMatch = 24;
  loc_route_ = loc_curve_ = -1;
  const auto& H = recent_;
  const int nh = int(H.size());
  if (nh == 0) return;
  auto same = [](const LapFinder::Curve& c, const TrackMap::Elem& e) {
    return (c.type == SegType::CURVE_L) == (e.turn_deg > 0) && c.pieces == e.seen_pieces &&
           c.kink == e.kink;
  };
  struct Cand {
    int r, j;
    float x, y;    // where its newest curve ends (display frame)
    float px, py;  // where the curve before it ends
  };
  std::vector<Cand> cand;  // the longest matches
  int best = 0;
  const auto& R = layout.routes();
  for (int r = 0; r < int(R.size()); r++) {
    const TrackMap& m = R[r].map;
    int p = 0;
    while (m.curve_elem(p) >= 0) ++p;
    for (int j = 0; j < p; j++) {
      int k = 0;
      while (k < nh && k < kMaxMatch &&
             same(H[nh - 1 - k], m.elems()[m.curve_elem(((j - k) % p + p) % p)]))
        ++k;
      if (k < kMinMatch || k < best) continue;
      if (k > best) cand.clear();
      best = k;
      // where it and the curve before it end, in the display frame (placed routes)
      float x, y, h, dx = 0, dy = 0, px = 0, py = 0, dh;
      if (R[r].placed) {
        m.point_at(m.curve_elem(j), 1.0f, &x, &y, &h);
        layout.to_display(r, x, y, h, &dx, &dy, &dh);
        m.point_at(m.curve_elem((j - 1 + p) % p), 1.0f, &x, &y, &h);
        layout.to_display(r, x, y, h, &px, &py, &dh);
      }
      cand.push_back({r, j, dx, dy, px, py});
    }
  }
  const bool had_last = have_last_;
  have_last_ = false;
  if (cand.empty()) return;
  // Several equally long matches: keep those whose previous curve ended where
  // the train was last located; then they must all be one place on shared
  // track.
  if (cand.size() > 1 && had_last) {
    std::vector<Cand> near;
    for (const auto& c : cand)
      if (R[c.r].placed && std::hypot(c.px - last_x_, c.py - last_y_) < 30.0f) near.push_back(c);
    if (!near.empty()) cand = near;
  }
  for (const auto& c : cand)
    if (cand.size() > 1 && (!R[c.r].placed || std::hypot(c.x - cand[0].x, c.y - cand[0].y) > 30.0f))
      return;
  loc_route_ = cand[0].r;
  loc_curve_ = cand[0].j;
  if (R[loc_route_].placed) {
    last_x_ = cand[0].x;
    last_y_ = cand[0].y;
    have_last_ = true;
  }
}

// "gyro <scale> <laps>" (the gyro scale learned so far: without it the
// heading drifts ~0.2 deg/s on a fresh boot, enough to keep the locator
// unsure for the first laps), then the layout.
std::string Pipeline::save_layout(const std::string& extra) const {
  char b[64];
  snprintf(b, sizeof b, "gyro %.5f %d\nfrozen %d\n", yaw.scale(), scale_laps_, frozen_ ? 1 : 0);
  std::string out = b;
  if (from_photo_) out += "photo 1\n";
  if (station_) {
    snprintf(b, sizeof b, "station %.1f %.1f\n", st_x_, st_y_);
    out += b;
  }
  return out + extra + layout.save();
}

void Pipeline::set_station(float x, float y) {
  station_ = true;
  st_x_ = x;
  st_y_ = y;
  ++layout_version_;
}

void Pipeline::clear_station() {
  if (!station_) return;
  station_ = false;
  ++layout_version_;
}

bool Pipeline::station_distance(float* d) const {
  // off the graph (track only drawn so far): the locator's sure place is a
  // look-alike on known track (run 26: the figure 8's other loop)
  if (!station_ || !gloc.sure() || fresh.off()) return false;
  float a = 0, b = 0;
  const bool ha = gloc.distance_to(st_x_, st_y_, +1, 2000.0f, &a);
  const bool hb = gloc.distance_to(st_x_, st_y_, -1, 100.0f, &b);
  if (!ha && !hb) return false;
  *d = !hb || (ha && a <= b) ? a : -b;
  return true;
}

bool Pipeline::next_stop(const StopRules& r, int skip_key, float* d, int* key) const {
  if (!gloc.sure() || fresh.off()) return false;
  bool have = false;
  float best = 0;
  float ds = 0;
  if (r.station && skip_key != kStationKey && station_distance(&ds) && ds >= 0) {
    best = ds;
    *key = kStationKey;
    have = true;
  }
  float raw = 0;
  int node = -1;
  if (gloc.distance_to_switch(have ? best + r.gap_cm : 2000.0f, r.split, r.trail, r.gap_cm,
                              skip_key, -1, &raw, &node)) {
    best = raw - r.gap_cm;
    *key = node;
    have = true;
  }
  if (have) *d = best;
  return have;
}

bool Pipeline::stop_distance(const StopRules& r, int key, float* d) const {
  if (!gloc.sure() || fresh.off() || key < 0) return false;
  if (key == kStationKey) return r.station && station_distance(d);
  const bool facing = key % 3 == 0;
  if (!(facing ? r.split : r.trail)) return false;
  float raw = 0;
  int node = -1;
  if (!gloc.distance_to_switch(2000.0f, facing, !facing, 0.0f, -1, key, &raw, &node)) return false;
  *d = raw - r.gap_cm;
  return true;
}

void Pipeline::set_frozen(bool f) {
  f = f && layout.placed_count() > 0;
  if (f == frozen_) return;
  frozen_ = f;
  if (!f) from_photo_ = false;
  if (f) fresh.reset();  // nothing new to draw on a fixed layout
  ++layout_version_;     // saved with it
}

bool Pipeline::load_layout(const std::string& text, float* k2, int* laps2) {
  const char* p = text.c_str();
  float k = 0;
  int laps = 0, used = 0;
  if (sscanf(p, "gyro %f %d\n%n", &k, &laps, &used) == 2 && used > 0) {
    if (k > 0.97f && k < 1.03f) {
      yaw.set_scale(k);
      scale_laps_ = laps;
    }
    p += used;
  }
  int fz = 0;
  used = 0;
  const bool have_fz = sscanf(p, "frozen %d\n%n", &fz, &used) == 1 && used > 0;
  if (have_fz) p += used;
  int ph = 0;
  used = 0;
  const bool have_ph = sscanf(p, "photo %d\n%n", &ph, &used) == 1 && used > 0;
  if (have_ph) p += used;
  float sx = 0, sy = 0;
  used = 0;
  const bool have_st = sscanf(p, "station %f %f\n%n", &sx, &sy, &used) == 2 && used > 0;
  if (have_st) p += used;
  float g2 = 0;
  int l2 = 0;
  used = 0;
  if (sscanf(p, "gyro2 %f %d\n%n", &g2, &l2, &used) == 2 && used > 0) {
    p += used;
    if (k2 && laps2) {
      *k2 = g2;
      *laps2 = l2;
    }
  }
  if (!layout.load(p)) return false;
  station_ = have_st;
  st_x_ = sx;
  st_y_ = sy;
  frozen_ = have_fz && fz && layout.placed_count() > 0;
  adopt_layout(layout.placed_count() > 0, frozen_);
  from_photo_ = have_ph && ph && frozen_;
  photo_sure_cm_ = 0;
  return true;
}

void Pipeline::adopt_layout(bool loaded, bool frozen) {
  gloc.reset();
  gloc.set_graph(layout.graph());
  ++graph_version_;
  fresh.reset();
  layout_loaded_ = loaded;
  frozen_ = frozen;
  unplaced_laps_ = 0;
}

void Pipeline::relink() {
  gloc.set_graph(layout.graph());
  fresh.recheck(gloc);
  ++graph_version_;
}

void Pipeline::restore_scale(float k, int laps) {
  if (k > 0.97f && k < 1.03f) {
    yaw.set_scale(k);
    scale_laps_ = laps;
  }
}

Radius Pipeline::live_radius(bool* certain) const {
  if (radius.live_valid()) {
    if (certain) *certain = true;
    const float split = split_cm_now_ > 0 ? split_cm_now_ : radius.params().split_cm;
    return radius.live_cm() < split ? Radius::R40 : Radius::R56;
  }
  return seg.live_radius(certain);
}

void Pipeline::place_by_trails() {
  const auto& R = layout.routes();
  for (int i = 0; i < int(R.size()); i++) {
    if (R[i].placed || !R[i].map.valid()) continue;
    // its turning: + left (net heading over the lap)
    float turn = 0;
    for (const auto& e : R[i].map.elems()) turn += e.turn_deg;
    const float len = R[i].map.length_cm();
    for (const auto& t : fresh.trails()) {
      if (!t.closed || int(t.pts.size()) - t.loop_from < 8) continue;
      float tl = 0, tt = 0;
      for (size_t k = t.loop_from + 1; k < t.pts.size(); k++) {
        const auto &a = t.pts[k - 1], &b = t.pts[k];
        tl += std::hypot(b.x - a.x, b.y - a.y);
        tt += std::remainder(b.h - a.h, 360.0f);
      }
      if (tt * turn <= 0 || tl < 0.7f * len || tl > 1.3f * len) continue;
      std::vector<TrackLayout::GuidePt> g;
      for (size_t k = t.loop_from; k < t.pts.size(); k += 3) g.push_back({t.pts[k].x, t.pts[k].y, t.pts[k].h});
      if (layout.set_guide(i, g)) {
        ++layout_version_;
        unplaced_laps_ = 0;
        last_add_ = TrackLayout::ADDED;
        relink();
        return;  // the routes changed: once at a time
      }
    }
  }
}

void Pipeline::set_drive(bool known, int pct, float level) {
  // only a new setting restarts the steady time: the level also moves with
  // the battery voltage
  if (known != drv_known_ || (known && pct != drv_pct_)) drv_change_us_ = last_t_us_;
  const float x = !known ? 0.0f : (pct == 0 ? 0.0f : (level >= 0 ? level : std::fabs(float(pct))));
  if (known && !drv_known_) speed.step(1e3f, x);  // no lag from an unknown start
  drv_known_ = known;
  drv_pct_ = known ? pct : 0;
  drv_x_ = x;
}

float Pipeline::speed_now() const {
  // (0 means "not known" to the locator: it would take its default)
  if (speed_from_drive()) return std::max(0.1f, speed.speed_now());
  return curve_speed_cms_;
}

float Pipeline::coast(float dt) {
  if (!speed_from_drive()) return 0;
  speed.step(dt, drv_x_);
  return std::max(0.0f, speed.speed_now()) * dt;
}

void Pipeline::clear_map() {
  lapfind.reset();
  lapfind_laps_ = 0;
  map.clear();
  layout.clear();
  gloc.reset();
  fresh.reset();
  ++layout_version_;
  layout_loaded_ = false;
  frozen_ = false;
  from_photo_ = false;
  station_ = false;
  unplaced_laps_ = 0;
  last_add_ = TrackLayout::REFRESHED;
  loc_route_ = loc_curve_ = -1;
  recent_.clear();
  have_last_ = false;
  closed_trails_ = 0;
}

void Pipeline::reset(bool keep_layout) {
  yaw.reset();
  seg.reset();
  radius.reset();
  laps.reset();
  lapfind.reset();
  lapfind_laps_ = 0;
  map.clear();
  if (!keep_layout) layout.clear();
  gloc.reset();
  fresh.reset();
  ++layout_version_;
  layout_loaded_ = false;
  frozen_ = false;
  from_photo_ = false;
  station_ = false;
  unplaced_laps_ = 0;
  last_add_ = TrackLayout::REFRESHED;
  loc_route_ = loc_curve_ = -1;
  recent_.clear();
  have_last_ = false;
  closed_trails_ = 0;
  curve_speed_cms_ = 0;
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
  motor_off_ = hand_moved_ = false;
  hand_from_us_ = hand_until_us_ = drv_change_us_ = 0;
}

// Is the train being moved with its motor off? A knock also ends the stillness, for up to
// two 1 s blocks, so only a longer movement or a turn counts.
void Pipeline::check_hand(float dt) {
  // Rolling out after the setting went to 0: at least 1.5 s (a slow creep can pass for
  // standing). Pushed on before it ever stood: from 8 s on.
  constexpr int64_t kRollMinUs = 1500000, kRollMaxUs = 8000000;
  constexpr float kMoveS = 2.5f, kTurnDeg = 5.0f;
  if (!drv_known_ || drv_pct_ != 0) {
    motor_off_ = hand_moved_ = false;
    return;
  }
  if (!motor_off_) {
    const int64_t off_us = last_t_us_ - drv_change_us_;
    if (off_us < kRollMinUs || (!yaw.stationary() && off_us < kRollMaxUs)) return;
    motor_off_ = true;
    off_moving_s_ = 0;
    off_heading_ = yaw.heading_deg();
  }
  off_moving_s_ = yaw.stationary() ? 0.0f : off_moving_s_ + dt;
  if (!hand_moved_ && yaw.calibrated() &&
      (off_moving_s_ > kMoveS || std::fabs(yaw.heading_deg() - off_heading_) > kTurnDeg)) {
    hand_moved_ = true;
    hand_from_us_ = last_t_us_;
    gloc.lose();
    fresh.lose();
    lapfind.break_run();
    recent_.clear();
    loc_route_ = loc_curve_ = -1;
    have_last_ = false;
  }
  if (hand_moved_) hand_until_us_ = last_t_us_;
}

void Pipeline::feed(const Sample& s) {
  const float dt = last_t_us_ ? std::min(0.1f, std::max(0.0f, (s.t_us - last_t_us_) * 1e-6f)) : 0.0f;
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
  if (drv_known_) speed.step(dt, drv_x_);
  const float v_now = speed_now();
  check_hand(dt);
  const bool moving = !yaw.stationary() && !hand_moved_;  // by hand: how far is not known
  gloc.update(dt, yaw.heading_deg(), v_now, moving);
  if (from_photo_ && moving && gloc.sure()) {  // driven on the photo's map: proven
    photo_sure_cm_ += v_now * dt;
    if (photo_sure_cm_ >= kPhotoProvenCm) {
      from_photo_ = false;
      ++layout_version_;  // saved without the mark
    }
  }
  if (st != SegType::STRAIGHT && !fresh.off() && gloc.sure() && gloc.best_curvature() > 0.8f) {
    map_curv_ += gloc.best_curvature();
    ++map_curv_n_;
  }
  {
    uint8_t kind = TrackGraph::STRAIGHT;
    if (st != SegType::STRAIGHT) kind = live_radius(nullptr) == Radius::R56 ? TrackGraph::R56 : TrackGraph::R40;
    if (!frozen_) {
      fresh.update(dt, yaw.heading_deg(), v_now, kind, moving, gloc);
      int closed = 0;
      for (const auto& t : fresh.trails()) closed += t.closed;
      if (closed != closed_trails_) {
        closed_trails_ = closed;
        if (closed) place_by_trails();
      }
    }
  }

  Segment out;
  while (seg.pop(out)) {
    // moved by hand (or begun so): listed, but not for the map, laps, speeds
    const bool by_hand = hand_until_us_ > 0 && out.t_start_us <= hand_until_us_ &&
                         out.t_start_us + int64_t(out.duration_s * 1e6f) > hand_from_us_;
    if (out.type != SegType::STRAIGHT && !by_hand) {
      // the curve was closed on this sample, so radius.last_*() belongs to it
      out.radius_cm = radius.last_cm();
      out.radius_cm_valid = radius.last_valid();
      out.radius_weight = radius.last_weight();
      out.rate_steady_dps = radius.last_rate_dps();
      out.speed_accel_cms = radius.last_speed_cms();
      out.center_us = radius.last_center_us();
      pool_radius(out);
      lapfind.on_curve(out);
      if (lapfind.laps() != lapfind_laps_) {
        lapfind_laps_ = lapfind.laps();
        learn_scale();
        if (map.build(lapfind) && !frozen_) {
          last_add_ = layout.add(map, lapfind.laps());
          unplaced_laps_ = last_add_ == TrackLayout::UNPLACED ? unplaced_laps_ + 1 : 0;
          ++layout_version_;
          relink();
          if (last_add_ == TrackLayout::UNPLACED) place_by_trails();
        }
      }
      recent_.push_back(*lapfind.newest());
      // the train's speed in curves (steady turn rate x radius), for gloc
      if (!out.kink && out.rate_steady_dps > 0) {
        float r = out.radius == Radius::R56 ? 44.8f : 32.0f;
        if (map_curv_n_ > 20) r = 57.29578f * map_curv_n_ / map_curv_ > 38.0f ? 44.8f : 32.0f;
        const float v = out.rate_steady_dps * 3.14159265f / 180.0f * r;
        curve_speed_cms_ = curve_speed_cms_ > 0 ? 0.5f * (curve_speed_cms_ + v) : v;
        // the setting it ran at, if steady over the curve and the second
        // before it (the train has caught up with it)
        if (drv_known_ && drv_pct_ != 0 && drv_change_us_ < out.t_start_us - 1000000) {
          speed.learn(drv_x_, v);
          ++speed_learned_;
        }
      }
      while (recent_.size() > 32) recent_.pop_front();
      locate();
      // A curve off the lap keeps the old map (shown without the train) until
      // a new lap replaces it: stopping halfway through a curve must not lose it.
    }
    map_curv_ = 0;
    map_curv_n_ = 0;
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
