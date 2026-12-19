// Geometric car simulation for the host tests: a track built from LEGO pieces
// (centre line), a car whose two bogies ride it `wheelbase_cm` apart, and the
// device on the car body between them. The body's heading is the direction
// from the rear to the front bogie, so a curve shorter than the car is
// smeared out and small bends vanish, as on the real train. The yaw rate it
// gives goes through Sim (bias, noise, centripetal accel) into the Pipeline.
//
// Calibrated against runs 18/19: with 12 cm it reproduces the switch, its R40
// piece and the next curve to ~1 deg (30.1 / -29.6 / 88.8 vs 30.1 / -29.7 /
// 89.2 measured).
#pragma once
#include <cmath>
#include <functional>
#include <random>
#include <vector>

#include "piece_fit.h"
#include "sim.h"

struct TrackPath {
  struct Seg {
    double len_cm, curv;  // curvature 1/cm, + = left
  };
  std::vector<Seg> segs;

  TrackPath& straight(int pieces) {
    if (pieces > 0) segs.push_back({12.8 * pieces, 0.0});
    return *this;
  }
  TrackPath& arc(double deg, double r_cm) {
    segs.push_back({std::fabs(deg) * kDeg * r_cm, (deg > 0 ? 1.0 : -1.0) / r_cm});
    return *this;
  }
  TrackPath& r40(int pieces) { return arc(pieces * 22.5, 32.0); }   // - = right
  TrackPath& r56(int pieces) { return arc(pieces * 22.5, 44.8); }
  // A switch's diverging route entered at its points (facing): R40 S-bend,
  // 36.87 deg out, 14.37 back, net 22.5 towards `sg` (+1 left).
  TrackPath& switch_facing(int sg) { return arc(sg * 36.8699, 32.0).arc(-sg * 14.3699, 32.0); }
  // The same route driven from its branch end (trailing): the S-bend in
  // reverse, small bend first; net 22.5 towards `sg`.
  TrackPath& switch_trailing(int sg) { return arc(-sg * 14.3699, 32.0).arc(sg * 36.8699, 32.0); }
  // Its straight route: two straight pieces long (32 studs).
  TrackPath& switch_straight() { return straight(2); }
  TrackPath& then(const TrackPath& o) {
    segs.insert(segs.end(), o.segs.begin(), o.segs.end());
    return *this;
  }

  static constexpr double kDeg = 3.14159265358979 / 180.0;
};

// The track's centre line as a drawing (as lib/photo would give it): a point every 1 cm,
// x scale, x += shear * y, Gaussian noise; the points at arc lengths `at` (negative: from
// the end) go to *marks, without noise.
inline std::vector<tracking::FitPt> drawing(const TrackPath& t, float scale, float shear,
                                            float noise, unsigned seed, std::vector<float> at = {},
                                            std::vector<tracking::FitPt>* marks = nullptr) {
  std::mt19937 rng(seed);
  std::normal_distribution<float> nd(0.0f, noise > 0 ? noise : 1.0f);
  double len = 0;
  for (const auto& g : t.segs) len += g.len_cm;
  for (auto& a : at)
    if (a < 0) a += float(len);
  std::vector<tracking::FitPt> v;
  double x = 0, y = 0, h = 0.3, s = 0;
  auto out = [&](double px, double py) {
    return tracking::FitPt{float(px * scale + shear * py), float(py * scale)};
  };
  for (const auto& g : t.segs)
    for (double d = 0; d < g.len_cm; d += 1.0) {
      const double st = std::min(1.0, g.len_cm - d);
      for (float a : at)
        if (marks && s <= a && s + st > a) marks->push_back(out(x, y));
      const double hm = h + g.curv * st / 2;
      x += std::cos(hm) * st;
      y += std::sin(hm) * st;
      h += g.curv * st;
      s += st;
      tracking::FitPt p = out(x, y);
      if (noise > 0) {
        p.x += nd(rng);
        p.y += nd(rng);
      }
      v.push_back(p);
    }
  return v;
}

struct CarSim {
  Sim sim;
  double wheelbase_cm = 12.0;
  double speed_cms = 47.0;     // in curves
  // On straights the real train is faster (curves brake it), the tracker
  // expects 1.12 (TrackMap::Params::straight_speed_factor). The simulated
  // train keeps its speed; tests set the tracker to match (sim_pipeline()).
  double straight_speed_factor = 1.0;
  double step_cm = 0.1;
  double s_now = 0;  // where the car is on the path (cm), for `each`

  // Park (calibration), then drive the whole path once at constant speed.
  // `each`, if given, is called after every sample.
  void ride(tracking::Pipeline& p, const TrackPath& path, float park_s = 3.0f,
            const std::function<void(const tracking::Pipeline&)>& each = nullptr) {
    lay(path);
    sim.speed_mps = float(speed_cms / 100.0);
    sim.run(p, park_s, 0, false);
    while (!done()) {
      p.feed(sample());
      if (each) each(p);
      advance();
    }
  }

  // The same in single steps, for several cars side by side: lay(), then per
  // sample `sample()` (feed it), and `advance()`.
  void lay(const TrackPath& path) {
    pts.clear();
    straight.clear();
    double x = 0, y = 0, h = 0;
    pts.push_back({x, y});
    straight.push_back(true);
    for (const auto& s : path.segs)
      for (double d = 0; d < s.len_cm; d += step_cm) {
        h += s.curv * step_cm;
        x += std::cos(h) * step_cm;
        y += std::sin(h) * step_cm;
        pts.push_back({x, y});
        straight.push_back(s.curv == 0);
      }
    total = (pts.size() - 1) * step_cm;
    s_at = wheelbase_cm / 2;
    first = true;
  }
  bool done() const { return s_at >= total - wheelbase_cm / 2; }
  tracking::Sample sample() {
    const double dt = 1.0 / sim.rate_hz;
    const Pose f = at(s_at + wheelbase_cm / 2), r = at(s_at - wheelbase_cm / 2);
    const double hd = std::atan2(f.y - r.y, f.x - r.x);
    if (first) prev = hd;
    first = false;
    double d = hd - prev;
    while (d > 3.14159265358979) d -= 2 * 3.14159265358979;
    while (d < -3.14159265358979) d += 2 * 3.14159265358979;
    prev = hd;
    // standing (speed changed from `each`): no vibration, as parked
    sim.speed_mps = float(speed_cms / 100.0);
    s_now = s_at;
    return sim.make(float(d / TrackPath::kDeg / dt), speed_cms > 0.05);
  }
  void advance() {
    const double dt = 1.0 / sim.rate_hz;
    sim.t_us += int64_t(1e6 * dt);
    const size_t si = std::min(straight.size() - 1, size_t(std::max(0.0, s_at / step_cm)));
    s_at += speed_cms * (straight[si] ? straight_speed_factor : 1.0) * dt;
  }

 private:
  struct Pose {
    double x, y;
  };
  Pose at(double s) const {  // interpolated: a jittery rate biases the steady-rate fit
    const double u = std::max(0.0, std::min(double(pts.size() - 1), s / step_cm));
    const size_t i = std::min(pts.size() - 2, size_t(u));
    const double k = u - double(i);
    return Pose{pts[i].x + k * (pts[i + 1].x - pts[i].x), pts[i].y + k * (pts[i + 1].y - pts[i].y)};
  }
  std::vector<Pose> pts;
  std::vector<bool> straight;  // per point
  double total = 0, s_at = 0, prev = 0;
  bool first = true;
};
