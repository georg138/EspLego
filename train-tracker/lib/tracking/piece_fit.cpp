#include "piece_fit.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace tracking {

namespace {

constexpr float kRad = 3.14159265f / 180.0f;
constexpr float kPiece = 22.5f;
// a switch's diverging route on R40 (see track_map.cpp)
constexpr float kOut = 36.8699f;
constexpr float kBack = kOut - kPiece;

enum Unit : uint8_t { STRAIGHT, C40L, C40R, C56L, C56R, FACE_L, FACE_R, TRAIL_L, TRAIL_R, kUnits };

struct Pose {
  float x, y, h;  // h in deg
};

// Moves p along an arc (turn deg on radius r, signed turn = left), or straight (r = 0: len cm).
void move(Pose* p, float turn, float r, float len) {
  if (r <= 0) {
    p->x += std::cos(p->h * kRad) * len;
    p->y += std::sin(p->h * kRad) * len;
    return;
  }
  const float h = p->h * kRad, a = turn * kRad;
  const float sg = turn >= 0 ? 1.0f : -1.0f;
  p->x += sg * r * (std::sin(h + a) - std::sin(h));
  p->y -= sg * r * (std::cos(h + a) - std::cos(h));
  p->h += turn;
}

// One unit as a list of (turn, radius, length) parts.
struct Part {
  float turn, r, len;
};
std::vector<Part> parts(Unit u, const TrackMap::Params& mp) {
  const float a = mp.r40_cm, b = mp.r56_cm;
  switch (u) {
    case STRAIGHT: return {{0, 0, mp.piece_cm}};
    case C40L: return {{kPiece, a, 0}};
    case C40R: return {{-kPiece, a, 0}};
    case C56L: return {{kPiece, b, 0}};
    case C56R: return {{-kPiece, b, 0}};
    case FACE_L: return {{kOut, a, 0}, {-kBack, a, 0}};
    case FACE_R: return {{-kOut, a, 0}, {kBack, a, 0}};
    case TRAIL_L: return {{-kBack, a, 0}, {kOut, a, 0}};
    case TRAIL_R: return {{kBack, a, 0}, {-kOut, a, 0}};
    default: return {};
  }
}
float part_len(const Part& p) { return p.r > 0 ? std::fabs(p.turn) * kRad * p.r : p.len; }

float wrap180(float a) {
  a = std::fmod(a, 360.0f);
  if (a > 180) a -= 360;
  if (a <= -180) a += 360;
  return a;
}

}  // namespace

namespace {
// A fit before the position check: what fit_at found at one scale.
struct Draft {
  bool ok = false;
  std::string why;
  float score = 0;
  float scale = 1;
  std::vector<Unit> units;
  Pose origin{0, 0, 0};
  std::vector<FitPt> q;     // the drawing (x scale), smoothed, every 1 cm
  std::vector<FitPt> sw;    // the switches (x scale)
  std::vector<MustSwitch> must;  // where this loop takes a switch's diverging branch (x scale)
  bool known = false;            // ... and nowhere else (the photo's graph says so)
  std::vector<FitPt> guide; // x, y; heading in guide_h
  std::vector<float> guide_h;
};

// Nearest drawing point quickly: the drawing in 4 cm cells.
struct Grid {
  float x0 = 0, y0 = 0;
  int w = 0, h = 0;
  std::vector<std::vector<int>> cell;
  const std::vector<FitPt>* q = nullptr;
  Grid(const Grid&) = delete;
  explicit Grid(const std::vector<FitPt>& pts) : q(&pts) {
    float x1 = -1e9f, y1 = -1e9f;
    x0 = y0 = 1e9f;
    for (const FitPt& p : pts) {
      x0 = std::min(x0, p.x), y0 = std::min(y0, p.y);
      x1 = std::max(x1, p.x), y1 = std::max(y1, p.y);
    }
    x0 -= 8, y0 -= 8;
    w = int((x1 - x0) / 4) + 4;
    h = int((y1 - y0) / 4) + 4;
    cell.resize(size_t(w) * h);
    for (int i = 0; i < int(pts.size()); i++) cell[cid(pts[i].x, pts[i].y)].push_back(i);
  }
  int cid(float x, float y) const {
    const int cx = std::max(0, std::min(w - 1, int((x - x0) / 4)));
    const int cy = std::max(0, std::min(h - 1, int((y - y0) / 4)));
    return cy * w + cx;
  }
  // squared distance to the nearest point (exact within 4 cm, else a ring search)
  float d2(float x, float y, FitPt* at) const {
    const int cx = std::max(0, std::min(w - 1, int((x - x0) / 4)));
    const int cy = std::max(0, std::min(h - 1, int((y - y0) / 4)));
    float best = 1e18f;
    for (int r = 1; r < std::max(w, h); r++) {
      for (int yy = std::max(0, cy - r); yy <= std::min(h - 1, cy + r); yy++)
        for (int xx = std::max(0, cx - r); xx <= std::min(w - 1, cx + r); xx++)
          for (int i : cell[size_t(yy) * w + xx]) {
            const FitPt& c = (*q)[i];
            const float d = (c.x - x) * (c.x - x) + (c.y - y) * (c.y - y);
            if (d < best) {
              best = d;
              *at = c;
            }
          }
      if (best <= (r * 4.0f) * (r * 4.0f)) break;  // nothing nearer outside this ring
    }
    return best;
  }
};

// Units -> TrackMap elements: a straight (maybe 0 pieces) before every curve, a curve's
// pieces together, the junction's two S-bends as one pair.
std::vector<TrackMap::Elem> to_elems(const std::vector<Unit>& units) {
  std::vector<TrackMap::Elem> el;
  auto straight = [&]() -> TrackMap::Elem& {
    if (el.empty() || el.back().curve) {
      TrackMap::Elem s;
      el.push_back(s);
    }
    return el.back();
  };
  for (size_t i = 0; i < units.size(); i++) {
    const Unit u = units[i];
    if (u == STRAIGHT) {
      ++straight().pieces;
      continue;
    }
    const int sg = (u == C40L || u == C56L || u == FACE_L || u == TRAIL_L) ? 1 : -1;
    const bool wide = u == C56L || u == C56R;
    const bool sw = u >= FACE_L;
    if (!sw && !el.empty() && el.back().curve && !el.back().sw && !el.back().pair &&
        el.back().wide == wide && (el.back().turn_deg > 0) == (sg > 0)) {
      TrackMap::Elem& c = el.back();  // the same curve goes on
      ++c.pieces;
      c.seen_pieces = c.pieces;
      c.turn_deg += sg * kPiece;
      c.kink = false;
      continue;
    }
    straight();
    TrackMap::Elem c;
    c.curve = true;
    c.wide = wide;
    c.pieces = c.seen_pieces = 1;
    c.turn_deg = sg * kPiece;
    if (sw) {
      const bool trail = u >= TRAIL_L;
      const Unit next = i + 1 < units.size() ? units[i + 1] : STRAIGHT;
      if (trail && next == (sg > 0 ? FACE_L : FACE_R)) {  // the junction: both S-bends
        c.pair = true;
        c.pieces = c.seen_pieces = 2;
        c.turn_deg = 2 * sg * kPiece;
        ++i;
      } else {
        c.sw = true;
        c.trailing = trail;
      }
      c.kink = !c.pair;
    } else {
      c.kink = !wide;  // a lone R40 piece reads as a kink (it may grow into a curve above)
    }
    el.push_back(c);
  }
  // a one-piece R40 curve only stays a kink when it is by a switch, as LapFinder reads them
  for (size_t i = 0; i < el.size(); i++) {
    TrackMap::Elem& e = el[i];
    if (!e.curve || e.sw || e.pair || e.wide || e.pieces != 1) {
      if (!e.sw) e.kink = false;
      continue;
    }
    e.kink = true;
  }
  return el;
}

// The lap of units laid from origin, every ~2 cm, in the drawing's frame.
std::vector<FitPt> lay(const std::vector<Unit>& units, const Pose& origin,
                       const TrackMap::Params& mp, float* closure) {
  TrackMap m;
  m.set_params(mp);
  m.set_elems(to_elems(units), origin.h);
  if (closure) *closure = m.closure_cm();
  std::vector<FitPt> out;
  for (int i = 0; i < int(m.elems().size()); i++) {
    const int k = std::max(1, int(m.elems()[i].len_cm / 2));
    for (int j = 0; j < k; j++) {
      float x, y, h;
      m.point_at(i, float(j) / k, &x, &y, &h);
      out.push_back({x + origin.x, y + origin.y});
    }
  }
  return out;
}

// How well the lap fits the drawing q: squared distances x 2 cm, after moving it rigidly
// onto the drawing (origin is moved too), plus the gap at its end and its elements.
float pos_cost(const std::vector<Unit>& units, Pose* origin, const Grid& g,
               const FitParams& fp, const TrackMap::Params& mp) {
  float closure = 0;
  float total = 0;
  for (int round = 0; round < 3; round++) {
    const std::vector<FitPt> pts = lay(units, *origin, mp, &closure);
    // nearest drawing points
    std::vector<FitPt> nn(pts.size());
    total = 0;
    // (track beside a gap filler of the drawing does not count: it is not known there)
    for (size_t i = 0; i < pts.size(); i++) total += g.d2(pts[i].x, pts[i].y, &nn[i]) * 2.0f * nn[i].w;
    if (round == 2) break;
    // the best rotation + translation of pts onto nn (2D Procrustes), applied to origin
    double cx = 0, cy = 0, dx = 0, dy = 0, sw = 0;
    for (size_t i = 0; i < pts.size(); i++) {
      const double w = nn[i].w;
      cx += w * pts[i].x, cy += w * pts[i].y, dx += w * nn[i].x, dy += w * nn[i].y, sw += w;
    }
    if (sw <= 0) break;
    cx /= sw, cy /= sw, dx /= sw, dy /= sw;
    double sxy = 0, sxx = 0;
    for (size_t i = 0; i < pts.size(); i++) {
      const double ax = pts[i].x - cx, ay = pts[i].y - cy, bx = nn[i].x - dx, by = nn[i].y - dy;
      sxx += nn[i].w * (ax * bx + ay * by);
      sxy += nn[i].w * (ax * by - ay * bx);
    }
    const double a = std::atan2(sxy, sxx);
    const double ox = origin->x - cx, oy = origin->y - cy;
    origin->x = float(dx + std::cos(a) * ox - std::sin(a) * oy);
    origin->y = float(dy + std::sin(a) * ox + std::cos(a) * oy);
    origin->h += float(a / kRad);
  }
  int elems = 0;
  for (const auto& e : to_elems(units)) elems += e.curve;
  return total + 4.0f * closure * closure * mp.piece_cm + 0.1f * fp.element_cost * elems;
}

// Hill climbing on the unit list: a curve piece's radius swapped, two neighbours swapped,
// a straight added or taken away. Switch S-bends stay as they are.
// For each MustSwitch: how far the nearest facing S-bend of the lap starts / trailing one ends.
// Known: and must_cost for each S-bend where the loop takes no diverging branch.
float missing_cost(const std::vector<Unit>& us, const Pose& o, const std::vector<MustSwitch>& must,
                   bool known, const FitParams& fp, const TrackMap::Params& mp) {
  if (must.empty() && !known) return 0;
  std::vector<MustSwitch> got;
  Pose p = o;
  for (Unit u : us) {
    const Pose a = p;
    for (const Part& pt : parts(u, mp)) move(&p, pt.r > 0 ? pt.turn : 0, pt.r, part_len(pt));
    if (u >= FACE_L && u < TRAIL_L) got.push_back({a.x, a.y, true});
    if (u >= TRAIL_L) got.push_back({p.x, p.y, false});
  }
  float c = 0;  // growing with the distance (squared), all of it from switch_near_cm on
  for (const MustSwitch& m : must) {
    float d2 = fp.switch_near_cm * fp.switch_near_cm;
    for (const MustSwitch& e : got)
      if (e.facing == m.facing)
        d2 = std::min(d2, (e.x - m.x) * (e.x - m.x) + (e.y - m.y) * (e.y - m.y));
    c += fp.must_cost * d2 / (fp.switch_near_cm * fp.switch_near_cm);
  }
  if (known)
    for (const MustSwitch& e : got) {
      bool wanted = false;
      for (const MustSwitch& m : must)
        wanted = wanted || (e.facing == m.facing && std::hypot(e.x - m.x, e.y - m.y) < fp.switch_near_cm);
      if (!wanted) c += fp.must_cost;
    }
  return c;
}

std::vector<Unit> refine(std::vector<Unit> units, Pose* origin, const std::vector<FitPt>& q,
                         const std::vector<FitPt>& switches, const std::vector<MustSwitch>& must,
                         bool known, const FitParams& fp, const TrackMap::Params& mp) {
  auto near_sw = [&](const Pose& p) {
    for (const FitPt& s : switches)
      if (std::hypot(s.x - p.x, s.y - p.y) < fp.switch_near_cm) return true;
    return false;
  };
  // S-bends only where they belong: entered at the points they start at one, from the
  // branch they end at one
  auto switches_ok = [&](const std::vector<Unit>& us, const Pose& o) {
    Pose p = o;
    for (Unit u : us) {
      const Pose a = p;
      for (const Part& pt : parts(u, mp)) move(&p, pt.r > 0 ? pt.turn : 0, pt.r, part_len(pt));
      if (u >= FACE_L && u < TRAIL_L && !near_sw(a)) return false;
      if (u >= TRAIL_L && !near_sw(p)) return false;
    }
    return true;
  };
  auto dk = [&](Unit u) {
    return u == STRAIGHT ? 0 : (u == C40L || u == C56L || u == FACE_L || u == TRAIL_L) ? 1 : -1;
  };
  const Grid g(q);
  Pose org = *origin;
  float best = pos_cost(units, &org, g, fp, mp);
  best += missing_cost(units, org, must, known, fp, mp);
  for (int iter = 0; iter < 20; iter++) {
    std::vector<Unit> best_u;
    Pose best_o = org;
    auto tryit = [&](const std::vector<Unit>& cand) {
      if (!switches_ok(cand, org)) return;
      Pose o = org;
      float c = pos_cost(cand, &o, g, fp, mp);
      c += missing_cost(cand, o, must, known, fp, mp);
      if (c < best - 1.0f) {
        best = c;
        best_u = cand;
        best_o = o;
      }
    };
    const int n = int(units.size());
    for (int i = 0; i < n; i++) {
      const Unit u = units[i];
      // any other unit turning the same way (radius, an S-bend at a switch)
      for (int v = C40L; v < kUnits && u != STRAIGHT; v++)
        if (Unit(v) != u && dk(Unit(v)) == dk(u)) {
          std::vector<Unit> c(units);
          c[i] = Unit(v);
          tryit(c);
          if (i + 1 < n && units[i + 1] == STRAIGHT) {  // instead of it and the straight after
            std::vector<Unit> e(c);
            e.erase(e.begin() + i + 1);
            tryit(e);
          }
          // ... or that with a straight after it / instead of the next one
          c.insert(c.begin() + i + 1, STRAIGHT);
          tryit(c);
          if (i + 2 < int(c.size())) {
            c.erase(c.begin() + i + 2);
            tryit(c);
          }
        }
      // up to three units in a row -> one or two turning as much, about as long
      for (int w = 2; w <= 4 && i + w <= n; w++) {
        int want = 0;
        float len = 0;
        bool fixed = false;
        for (int j = i; j < i + w; j++) {
          want += dk(units[j]);
          for (const Part& pt : parts(units[j], mp)) len += part_len(pt);
          fixed = fixed || (units[j] >= FACE_L && units[j + 1 < n ? j + 1 : j] >= FACE_L);
        }
        if (fixed) continue;  // the junction pair stays
        for (int a = 0; a < kUnits; a++)
          for (int b = -1; b < kUnits; b++) {
            const int got = dk(Unit(a)) + (b >= 0 ? dk(Unit(b)) : 0);
            if (got != want) continue;
            float l = 0;
            for (const Part& pt : parts(Unit(a), mp)) l += part_len(pt);
            if (b >= 0)
              for (const Part& pt : parts(Unit(b), mp)) l += part_len(pt);
            if (std::fabs(l - len) > 6.0f) continue;
            std::vector<Unit> c(units.begin(), units.begin() + i);
            c.push_back(Unit(a));
            if (b >= 0) c.push_back(Unit(b));
            c.insert(c.end(), units.begin() + i + w, units.end());
            tryit(c);
          }
      }
      if (i + 1 < n && units[i] != units[i + 1] && units[i] < FACE_L && units[i + 1] < FACE_L) {
        std::vector<Unit> c(units);
        std::swap(c[i], c[i + 1]);
        tryit(c);
      }
      if (u == STRAIGHT) {
        std::vector<Unit> c(units);
        c.erase(c.begin() + i);
        tryit(c);
      }
      {
        std::vector<Unit> c(units);
        c.insert(c.begin() + i, STRAIGHT);
        tryit(c);
      }
    }
    if (best_u.empty()) break;
    units = best_u;
    org = best_o;
  }
  *origin = org;
  return units;
}

Draft fit_at(const std::vector<FitPt>& loop_in, const std::vector<FitPt>& switches,
             const FitParams& fp, const TrackMap::Params& mp, int rank) {
  Draft res;
  if (loop_in.size() < 8) {
    res.why = "too few points";
    return res;
  }
  // the drawing every 1 cm, closed
  auto resample = [](const std::vector<FitPt>& in) {
    std::vector<FitPt> out;
    float carry = 0;  // distance left over from the last segment
    for (size_t i = 0; i < in.size(); i++) {
      const FitPt a = in[i], b = in[(i + 1) % in.size()];
      const float d = std::hypot(b.x - a.x, b.y - a.y);
      float t = carry;
      for (; t < d; t += 1.0f)
        out.push_back({a.x + (b.x - a.x) * t / d, a.y + (b.y - a.y) * t / d, std::min(a.w, b.w)});
      carry = t - d;
    }
    return out;
  };
  // smoothed over +-k points: a skeleton's pixel noise would otherwise be followed by odd
  // pieces, and its zigzag would make the drawing longer than the track
  auto smooth = [](const std::vector<FitPt>& in, int k) {
    const int m = int(in.size());
    std::vector<FitPt> out(m);
    for (int i = 0; i < m; i++) {
      float x = 0, y = 0;
      for (int j = -k; j <= k; j++) {
        x += in[((i + j) % m + m) % m].x;
        y += in[((i + j) % m + m) % m].y;
      }
      out[i] = {x / (2 * k + 1), y / (2 * k + 1), in[i].w};
    }
    return out;
  };
  std::vector<FitPt> q = resample(loop_in);
  if (q.size() < 100) {
    res.why = "loop shorter than 1 m";
    return res;
  }
  q = resample(smooth(q, 3));
  const int n = int(q.size());
  auto at = [&](int i) { return q[((i % n) + n) % n]; };
  // heading at i: from the mean of the points w/2..w behind to the mean of those ahead
  // (averaged, so noise barely moves it)
  auto hdg = [&](int i, int w) {
    float ax = 0, ay = 0, bx = 0, by = 0;
    const int lo = std::max(1, w / 2);
    for (int k = lo; k <= w; k++) {
      ax += at(i - k).x;
      ay += at(i - k).y;
      bx += at(i + k).x;
      by += at(i + k).y;
    }
    return std::atan2(by - ay, bx - ax) / kRad;
  };
  // start in the middle of a long straight stretch (turning < 6 deg over 16 cm): the
  // rank-th longest
  std::vector<bool> flat(n);
  for (int i = 0; i < n; i++)
    flat[i] = q[i].w > 0.5f && std::fabs(wrap180(hdg(i + 9, 8) - hdg(i - 9, 8))) < 6.0f;
  std::vector<std::pair<int, int>> runs;  // length, middle
  for (int i = 0; i < n; i++) {
    if (!flat[i] || flat[(i + n - 1) % n]) continue;  // a run begins at i
    int k = 0;
    while (k < n && flat[(i + k) % n]) ++k;
    if (k >= 16) runs.push_back({k, (i + k / 2) % n});
  }
  std::sort(runs.rbegin(), runs.rend());
  if (rank >= int(runs.size()) && rank > 0) {
    res.why = "no other straight to start from";
    return res;
  }
  const int run_len = runs.empty() ? 0 : runs[rank].first;
  const int start = runs.empty() ? 0 : runs[rank].second;
  const int hw = std::max(4, std::min(25, run_len / 2 - 2));
  std::rotate(q.begin(), q.begin() + start, q.end());
  // its heading along that stretch
  const Pose p0{q[0].x, q[0].y, hdg(0, hw)};

  auto near_switch = [&](float x, float y) {
    for (const FitPt& s : switches)
      if (std::hypot(s.x - x, s.y - y) < fp.switch_near_cm) return true;
    return false;
  };

  // ---- the best pieces: dynamic programming over the heading along the drawing ----
  // Every piece has a fixed heading profile (straight: none, R40/R56: a steady turn, an
  // S-bend: out and back). At piece boundaries the track heads theta0 + k x 22.5 deg. So
  // the drawing's heading against its arc length is matched by a chain of pieces, with
  // state (position along the drawing, k, last piece), exactly and globally.
  const float H = 0.5f;                         // cm per step
  const int N = 2 * n;                          // steps around once
  const int K = 20;                             // |k| <= K: 450 deg either way
  // the drawing every H cm, a bit more than once around
  const int M = N + 200;
  std::vector<FitPt> d(M);
  for (int i = 0; i < M; i++) {
    const FitPt a = at(i / 2), b = at(i / 2 + 1);
    d[i] = (i & 1) ? FitPt{(a.x + b.x) / 2, (a.y + b.y) / 2, std::min(a.w, b.w)} : a;
  }
  // heading per step, unwrapped: from the mean of the points 1-3 cm behind to the mean of
  // those 1-3 cm ahead (little smoothing: an S-bend keeps its shape)
  std::vector<double> th(M);
  for (int i = 0; i < M; i++) {
    float ax = 0, ay = 0, bx = 0, by = 0;
    for (int k = 2; k <= 6; k++) {
      const FitPt pa = d[((i - k) % M + M) % M], pb = d[(i + k) % M];
      ax += pa.x, ay += pa.y, bx += pb.x, by += pb.y;
    }
    double h = std::atan2(by - ay, bx - ax) / kRad;
    const double prev = i ? th[i - 1] : p0.h;
    h += 360.0 * std::round((prev - h) / 360.0);
    th[i] = h;
  }
  const int turns = int(std::lround((th[N] - th[0]) / 360.0));
  const int k_end = turns * 16;
  if (std::abs(k_end) > K) {
    res.why = "the loop turns more than once";
    return res;
  }
  // prefix sums: the cost of a linear heading profile over a range of steps in O(1)
  // (weighted by the points' w: gap fillers do not count)
  std::vector<double> S0(M + 1, 0), S1(M + 1, 0), S2(M + 1, 0), W0(M + 1, 0), W1(M + 1, 0),
      W2(M + 1, 0);
  for (int i = 0; i < M; i++) {
    const double w = d[i].w;
    S0[i + 1] = S0[i] + w * th[i];
    S1[i + 1] = S1[i] + w * th[i] * th[i];
    S2[i + 1] = S2[i] + w * double(i) * th[i];
    W0[i + 1] = W0[i] + w;
    W1[i + 1] = W1[i] + w * i;
    W2[i + 1] = W2[i] + w * double(i) * i;
  }
  // sum over idx in [lo, hi] of w (th[idx] - alpha - b * idx)^2
  auto range_cost = [&](int lo, int hi, double alpha, double b) {
    if (hi < lo) return 0.0;
    const double cnt = W0[hi + 1] - W0[lo];
    const double si = W1[hi + 1] - W1[lo];
    const double si2 = W2[hi + 1] - W2[lo];
    const double t0 = S0[hi + 1] - S0[lo], t1 = S1[hi + 1] - S1[lo], t2 = S2[hi + 1] - S2[lo];
    return t1 - 2 * alpha * t0 - 2 * b * t2 + cnt * alpha * alpha + 2 * alpha * b * si +
           b * b * si2;
  };
  // each unit: its length in steps, net pieces, heading profile as linear segments
  struct Seg {
    int m0, m1;    // steps (m0, m1]
    double a, b;   // heading = a + b * m (deg, from the unit's start heading)
  };
  struct UnitShape {
    int len;
    int dk;
    std::vector<Seg> segs;
  };
  std::vector<UnitShape> shape(kUnits);
  for (int u = 0; u < kUnits; u++) {
    UnitShape& us = shape[u];
    double h = 0;
    int m = 0;
    for (const Part& pt : parts(Unit(u), mp)) {
      const int steps = std::max(1, int(std::lround(part_len(pt) / H)));
      const double b = (pt.r > 0 ? pt.turn : 0.0) / steps;
      us.segs.push_back({m, m + steps, h - b * m, b});
      h += pt.r > 0 ? pt.turn : 0.0;
      m += steps;
    }
    us.len = m;
    us.dk = int(std::lround(h / kPiece));
  }
  std::vector<char> sw_near(M);
  for (int i = 0; i < M; i++) sw_near[i] = near_switch(d[i].x, d[i].y);
  const int KS = 2 * K + 1;
  const double theta0 = p0.h;
  auto unit_cost = [&](int u, int i, int k) {
    const double c = theta0 + k * kPiece;
    double sum = 0;
    for (const Seg& sg : shape[u].segs)  // heading c + a + b (idx - i) = (c + a - b i) + b idx
      sum += range_cost(i + sg.m0 + 1, i + sg.m1, c + sg.a - sg.b * i, sg.b);
    return float(sum * H);
  };
  auto elem_cost = [&](int prev, int u) {
    if (u == STRAIGHT) return 0.0f;
    if ((u == FACE_L && prev == TRAIL_L) || (u == FACE_R && prev == TRAIL_R)) return 0.0f;  // the pair
    if (u < FACE_L && prev == u) return 0.0f;  // the same curve goes on
    return fp.element_cost;
  };
  const int end_slack = 4;  // steps: the lap may end this far from once around
  auto idx = [&](int i, int k, int u) { return (size_t(i) * KS + (k + K)) * kUnits + u; };
  std::vector<float> cost;
  std::vector<int8_t> from;  // the unit before (whose end is this state)
  float best_score = 1e30f;
  int best_off = -1;
  std::vector<Unit> best_units;
  std::vector<int> best_starts;  // step (absolute) where each unit starts
  for (int off = 0; off < int(mp.piece_cm / H); off += 4) {  // where a piece begins: every 2 cm
    const int L = N + end_slack;
    cost.assign(size_t(L + 1) * KS * kUnits, 1e30f);
    from.assign(cost.size(), -1);
    cost[idx(0, 0, STRAIGHT)] = 0;
    for (int i = 0; i <= L; i++)
      for (int k = -K; k <= K; k++)
        for (int pu = 0; pu < kUnits; pu++) {
          const float c0 = cost[idx(i, k, pu)];
          if (c0 >= 1e29f) continue;
          for (int u = 0; u < kUnits; u++) {
            const UnitShape& us = shape[u];
            const int j = i + us.len, kk = k + us.dk;
            if (j > L || kk < -K || kk > K) continue;
            if (u >= FACE_L && u < TRAIL_L && !sw_near[off + i]) continue;  // starts at the points
            if (u >= TRAIL_L && !sw_near[off + j]) continue;                // ends at the points
            const float c = c0 + elem_cost(pu, u) + unit_cost(u, off + i, k);
            float& dst = cost[idx(j, kk, u)];
            if (c < dst) {
              dst = c;
              from[idx(j, kk, u)] = int8_t(pu);
            }
          }
        }
    for (int e = N - end_slack; e <= L; e++)
      for (int u = 0; u < kUnits; u++) {
        const float c = cost[idx(e, k_end, u)] + fp.element_cost * 0.1f * float((e - N) * (e - N));
        if (c >= best_score) continue;
        // back through the units
        std::vector<Unit> us;
        std::vector<int> st;
        int i = e, k = k_end, cu = u;
        while (i > 0) {
          const int pu = from[idx(i, k, cu)];
          if (pu < 0) break;
          us.push_back(Unit(cu));
          i -= shape[cu].len;
          k -= shape[cu].dk;
          st.push_back(off + i);
          cu = pu;
        }
        if (i != 0) continue;
        best_score = c;
        best_off = off;
        std::reverse(us.begin(), us.end());
        std::reverse(st.begin(), st.end());
        best_units = us;
        best_starts = st;
      }
  }
  if (best_off < 0) {
    res.why = "the pieces do not close: not LEGO track, or parts it does not know";
    return res;
  }
  std::vector<Unit> units = best_units;
  std::vector<Pose> starts;  // pose at each unit's start
  {
    int k = 0;
    for (size_t i = 0; i < units.size(); i++) {
      const FitPt p = d[best_starts[i] % M];
      starts.push_back({p.x, p.y, float(theta0 + k * kPiece)});
      k += shape[units[i]].dk;
    }
  }
  // start the lap where its first straight begins: trailing straights move to the front
  int lead = 0;
  while (lead < int(units.size()) && units[units.size() - 1 - lead] == STRAIGHT) ++lead;
  if (lead == int(units.size())) {
    res.why = "no curves";
    return res;
  }
  const Pose origin = lead ? starts[units.size() - lead] : starts[0];
  std::rotate(units.begin(), units.end() - lead, units.end());

  res.units = units;
  res.origin = origin;
  res.q = q;
  res.sw = switches;
  for (int i = 0; i < n; i += 6) {
    res.guide.push_back(q[i]);
    res.guide_h.push_back(float(hdg(i, 4)));
  }
  res.ok = true;
  res.score = best_score;
  return res;
}

// The position check, then the result.
FitResult finish(const Draft& d, const FitParams& fp, const TrackMap::Params& mp) {
  FitResult res;
  res.scale = d.scale;
  if (!d.ok) {
    res.why = d.why;
    return res;
  }
  // a last check in position (the heading match can confuse an R40 piece with an R56 one,
  // or misplace a piece by one): small swaps kept while the lap fits the drawing better
  Pose org = d.origin;
  const std::vector<Unit> units = refine(d.units, &org, d.q, d.sw, d.must, d.known, fp, mp);
  {
    Pose o = org;
    res.score = pos_cost(units, &o, Grid(d.q), fp, mp);
    res.score += missing_cost(units, o, d.must, d.known, fp, mp);
  }
  res.map.set_params(mp);
  res.map.set_elems(to_elems(units), org.h);
  res.start_x = org.x;
  res.start_y = org.y;
  res.closure_cm = res.map.closure_cm();
  const Grid g(d.q);
  double s2 = 0;
  int ns = 0;
  for (const FitPt& p : lay(units, org, mp, nullptr)) {
    FitPt at;
    const float d2 = g.d2(p.x, p.y, &at);
    if (at.w < 0.5f) continue;  // beside a gap filler
    s2 += d2;
    ++ns;
    res.max_cm = std::max(res.max_cm, std::sqrt(d2));
  }
  res.rms_cm = ns ? float(std::sqrt(s2 / ns)) : 0;
  for (size_t i = 0; i < d.guide.size(); i++) res.guide.push_back({d.guide[i].x, d.guide[i].y, d.guide_h[i]});
  res.ok = true;
  return res;
}

// From the three longest straights (one may be mis-found in a noisy drawing): the best.
Draft fit_best(const std::vector<FitPt>& loop, const std::vector<FitPt>& switches,
               const FitParams& fp, const TrackMap::Params& mp, int ranks = 3) {
  Draft best = fit_at(loop, switches, fp, mp, 0);
  for (int rank = 1; rank < ranks; rank++) {
    Draft r = fit_at(loop, switches, fp, mp, rank);
    if (r.ok && (!best.ok || r.score < best.score)) best = std::move(r);
  }
  return best;
}
}  // namespace

std::vector<FitResult> fit_loops(const std::vector<std::vector<FitPt>>& loops,
                                 const std::vector<FitPt>& switches, const FitParams& fp,
                                 const TrackMap::Params& mp) {
  return fit_loops(loops, switches, {}, fp, mp);
}

std::vector<FitResult> fit_loops(const std::vector<std::vector<FitPt>>& loops,
                                 const std::vector<FitPt>& switches,
                                 const std::vector<std::vector<MustSwitch>>& must, const FitParams& fp,
                                 const TrackMap::Params& mp) {
  auto one = [&](size_t i, float k, int ranks) {
    std::vector<FitPt> sw(switches);
    for (auto& p : sw) p.x *= k, p.y *= k;
    std::vector<FitPt> l(loops[i]);
    for (auto& p : l) p.x *= k, p.y *= k;
    Draft d = fit_best(l, sw, fp, mp, ranks);
    d.scale = k;
    d.known = i < must.size();
    if (d.known)
      for (MustSwitch m : must[i]) d.must.push_back({m.x * k, m.y * k, m.facing});
    return d;
  };
  auto at = [&](float k, int ranks) {
    std::vector<Draft> rs;
    for (size_t i = 0; i < loops.size(); i++) rs.push_back(one(i, k, ranks));
    return rs;
  };
  // all loops must fit; then the least score per cm of track (a larger scale makes the
  // same drawing longer and its score larger)
  auto score = [](const std::vector<Draft>& rs) {
    float s = 0;
    for (const auto& r : rs) {
      if (!r.ok) return 1e30f;
      s += r.score;
    }
    return rs.empty() ? 1e30f : s / rs[0].scale;
  };
  // coarse first (every 2 %, from the longest straight only), then finely around the best
  // two (from each of the three longest straights)
  std::vector<std::pair<float, std::vector<Draft>>> cand;
  const float step = std::max(fp.scale_step, 1e-3f);
  if (fp.scale_hi <= fp.scale_lo) {
    std::vector<Draft> r = at(fp.scale_lo, 3);
    cand.push_back({score(r), std::move(r)});
  } else {
    const float coarse = std::max(step, std::min(0.02f, (fp.scale_hi - fp.scale_lo) / 4));
    std::vector<std::pair<float, float>> rough;  // score, scale
    for (float k = fp.scale_lo; k <= fp.scale_hi + 1e-4f; k += coarse)
      rough.push_back({score(at(k, 1)), k});
    std::sort(rough.begin(), rough.end());
    std::vector<float> ks;
    for (size_t c = 0; c < rough.size() && c < 2; c++)
      for (float k = rough[c].second - coarse + step; k < rough[c].second + coarse - 1e-4f; k += step) {
        if (k < fp.scale_lo - 1e-4f || k > fp.scale_hi + 1e-4f) continue;
        bool have = false;
        for (float o : ks) have = have || std::fabs(o - k) < step / 2;
        if (!have) ks.push_back(k);
      }
    for (float k : ks) {
      std::vector<Draft> r = at(k, 3);
      cand.push_back({score(r), std::move(r)});
    }
  }
  std::sort(cand.begin(), cand.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });
  // the heading match does not tell nearby scales apart well: the best three, checked in
  // position, and the one fitting best per cm of track
  std::vector<FitResult> out;
  float best = 1e30f;
  for (size_t c = 0; c < cand.size() && c < 3; c++) {
    if (cand[c].first >= 1e29f) break;
    std::vector<FitResult> rs;
    float s = 0;
    for (const Draft& d : cand[c].second) {
      rs.push_back(finish(d, fp, mp));
      s += rs.back().ok ? rs.back().score : 1e30f;
    }
    s /= cand[c].second[0].scale;
    if (out.empty() || s < best) {
      best = s;
      out = std::move(rs);
    }
  }
  if (out.empty())
    for (const Draft& d : cand[0].second) out.push_back(finish(d, fp, mp));
  if (fp.loop_scale <= 0 || out.empty() || !out[0].ok) return out;
  // each loop on its own around the common scale, all checked in position (the heading match
  // alone does not tell nearby scales apart)
  const float k0 = out[0].scale;
  for (size_t i = 0; i < loops.size(); i++) {
    std::vector<std::pair<float, Draft>> ds;
    const float lstep = std::max(step, 0.01f);
    for (float k = k0 * (1 - fp.loop_scale); k <= k0 * (1 + fp.loop_scale) + 1e-4f; k += lstep) {
      if (std::fabs(k - k0) < lstep / 2) continue;
      Draft d = one(i, k, 3);
      if (d.ok) ds.push_back({d.score / k, std::move(d)});
    }
    std::sort(ds.begin(), ds.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    float have = out[i].ok ? out[i].score / out[i].scale : 1e30f;
    for (size_t c = 0; c < ds.size(); c++) {
      FitResult f = finish(ds[c].second, fp, mp);
      if (f.ok && f.score / f.scale < have) have = f.score / f.scale, out[i] = std::move(f);
    }
  }
  return out;
}

FitResult fit_loop(const std::vector<FitPt>& loop, const std::vector<FitPt>& switches,
                   const FitParams& fp, const TrackMap::Params& mp) {
  return fit_loops({loop}, switches, fp, mp)[0];
}

std::string describe(const TrackMap& m) {
  std::string s;
  char b[16];
  for (const auto& e : m.elems()) {
    if (!s.empty()) s += ' ';
    if (!e.curve) {
      snprintf(b, sizeof b, "s%d", e.pieces);
    } else {
      const bool left = e.turn_deg > 0;
      char c = e.pair ? (left ? 'P' : 'Q')
                      : e.sw ? (e.trailing ? 'T' : 'F')
                             : e.wide ? (left ? 'W' : 'V') : (left ? 'L' : 'R');
      if (e.sw) snprintf(b, sizeof b, "%c%c", c, left ? '+' : '-');
      else snprintf(b, sizeof b, "%c%d%s", c, e.pieces, e.kink ? "k" : "");
    }
    s += b;
  }
  return s;
}

}  // namespace tracking
