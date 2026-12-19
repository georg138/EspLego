#include "track_map.h"

#include <cstdio>

#include <algorithm>
#include <cmath>

namespace tracking {

namespace {
constexpr float kRad = 3.14159265f / 180.0f;
}

int TrackMap::straight_before(int j) const {
  const int c = curve_elem(j);
  if (c < 0) return -1;
  const int s = c == 0 ? int(elems_.size()) - 1 : c - 1;
  return !elems_[s].curve ? s : -1;
}

int TrackMap::straight_pieces() const {
  int n = 0;
  for (const auto& e : elems_)
    if (!e.curve) n += e.pieces;
  return n;
}

namespace {
// End of an arc of radius r turning turn_deg (signed) from (x0, y0, h0_deg).
void arc(float x0, float y0, float h0_deg, float turn_deg, float r, float* x, float* y) {
  const float h = h0_deg * kRad, a = turn_deg * kRad;
  const float sg = turn_deg >= 0 ? 1.0f : -1.0f;
  *x = x0 + sg * r * (std::sin(h + a) - std::sin(h));
  *y = y0 - sg * r * (std::cos(h + a) - std::cos(h));
}
// A LEGO switch's diverging route is an S-bend on R40: out by atan(3/4) =
// 36.87 deg, back by 14.37, 22.5 net (transponderings.blog, "The straight,
// the curved and the pointy"); it ends 26.2 cm along, 10.4 cm sideways.
// Run 18/19's layout (2 straights before it, 5 opposite) closes exactly
// with it when the R40 piece behind it follows directly.
constexpr float kSwitchOut = 36.8699f;
constexpr float kSwitchBack = kSwitchOut - 22.5f;
// Arc lengths on R40: one switch's S-bend, and the figure 8's junction (a
// trailing switch's reversed S-bend straight into a facing one's).
constexpr float kSwitchLenDeg = kSwitchOut + kSwitchBack;
constexpr float kPairLenDeg = 2 * kSwitchLenDeg;
}  // namespace

void TrackMap::point_at(int i, float t, float* x, float* y, float* hdg) const {
  const Elem& e = elems_[i];
  t = std::min(1.0f, std::max(0.0f, t));
  if (!e.curve) {
    const float h = e.hdg_deg * kRad;
    *x = e.x + std::cos(h) * e.len_cm * t;
    *y = e.y + std::sin(h) * e.len_cm * t;
    *hdg = e.hdg_deg;
    return;
  }
  const float r = e.wide ? p_.r56_cm : p_.r40_cm;
  if (e.sw || e.pair) {
    // walk the bends (signed degrees on R40) to fraction t of their length
    const float sg = e.turn_deg >= 0 ? 1.0f : -1.0f;
    const float one[2] = {e.trailing ? -sg * kSwitchBack : sg * kSwitchOut,
                          e.trailing ? sg * kSwitchOut : -sg * kSwitchBack};
    const float two[3] = {-sg * kSwitchBack, 2 * sg * kSwitchOut, -sg * kSwitchBack};
    const float* bends = e.pair ? two : one;
    const int nb = e.pair ? 3 : 2;
    float s = t * (e.pair ? kPairLenDeg : kSwitchLenDeg);
    float px = e.x, py = e.y, ph = e.hdg_deg;
    for (int k = 0; k < nb; k++) {
      const float len = std::fabs(bends[k]);
      const float go = std::min(s, len);
      const float turn = bends[k] >= 0 ? go : -go;
      float nx, ny;
      arc(px, py, ph, turn, r, &nx, &ny);
      px = nx;
      py = ny;
      ph += turn;
      s -= go;
      if (s <= 0) break;
    }
    *x = px;
    *y = py;
    *hdg = ph;
    return;
  }
  arc(e.x, e.y, e.hdg_deg, e.turn_deg * t, r, x, y);
  *hdg = e.hdg_deg + e.turn_deg * t;
}

void TrackMap::walk(float* end_x, float* end_y) {
  float x = 0, y = 0, hdg = rot_deg_;
  min_x_ = max_x_ = min_y_ = max_y_ = 0;
  length_cm_ = 0;
  for (size_t i = 0; i < elems_.size(); i++) {
    Elem& e = elems_[i];
    e.x = x;
    e.y = y;
    e.hdg_deg = hdg;
    // sample the element for the bounding box
    const int n = e.curve ? std::max(2, e.pieces * 4) : 1;
    for (int k = 1; k <= n; k++) {
      float px, py, ph;
      point_at(int(i), float(k) / n, &px, &py, &ph);
      min_x_ = std::min(min_x_, px);
      max_x_ = std::max(max_x_, px);
      min_y_ = std::min(min_y_, py);
      max_y_ = std::max(max_y_, py);
    }
    point_at(int(i), 1.0f, &x, &y, &hdg);
    length_cm_ += e.len_cm;
  }
  *end_x = x;
  *end_y = y;
}

bool TrackMap::build(const LapFinder& f) {
  clear();
  rot_deg_ = 0;
  diameter_cm_ = 0;
  if (!f.found()) return false;
  const int p = f.period();
  const int laps = std::max(1, f.laps_kept());

  // R40 or R56 per lap position, from its accel radius averaged over the laps
  // (single curves scatter by 10-30 %, the mean of several much less). Two
  // radii when the sorted means have a gap of more than radius_gap: below it
  // R40, above R56. Otherwise one radius, against single_split_cm (not the
  // pipeline's learned split: in a one-radius layout that is learned from
  // noise). Kinks and positions with fewer than two valid readings take the
  // tag most laps gave them.
  std::vector<bool> wide(p);
  {
    std::vector<float> mean(p, 0.0f);
    std::vector<float> sorted;
    for (int j = 0; j < p; j++) {
      const LapFinder::Curve* c = f.lap_curve(j);
      float s = 0;
      int n = 0, tags = 0, w = 0;
      for (int b = 0; b < laps; b++)
        if (const LapFinder::Curve* cb = f.lap_curve(j, b)) {
          ++tags;
          w += cb->wide;
          if (cb->radius_cm > 0) {
            s += cb->radius_cm;
            ++n;
          }
        }
      wide[j] = 2 * w > tags;
      if (c->kink) {  // a single piece by a switch: the R40 piece that straightens it
        wide[j] = false;
        continue;
      }
      if (n >= 2) {  // one reading may be an outlier (e.g. before the axis is learned)
        mean[j] = s / n;
        sorted.push_back(mean[j]);
      }
    }
    std::sort(sorted.begin(), sorted.end());
    float split = p_.single_split_cm, gap = 1.0f;
    for (size_t i = 1; i < sorted.size(); i++)
      if (sorted[i] / sorted[i - 1] > gap) {
        gap = sorted[i] / sorted[i - 1];
        if (gap >= p_.radius_gap) split = std::sqrt(sorted[i] * sorted[i - 1]);
      }
    if (gap < p_.radius_gap) split = p_.single_split_cm;
    for (int j = 0; j < p; j++)
      if (mean[j] > 0) wide[j] = mean[j] >= split;
  }

  // Speed of each curve (cm/s), averaged over the laps kept, from two
  // measurements: the steady part's turn rate x the piece's radius (the mean
  // rate would include the entry/exit ramps and read 10-20 % low), and the
  // centripetal accel / turn rate. The accel reads high by the car's lean,
  // the same factor its radius reads high by: measured / true radius over the
  // lap's curves. Switch kinks only use the turn rate (their S-bend and short
  // length leave no clean accel signal).
  auto steady = [](const LapFinder::Curve* c) {
    return c->rate_steady_dps > 0 ? c->rate_steady_dps : c->rate_dps;
  };
  double lean_sum = 0;
  int lean_n = 0;
  for (int j = 0; j < p; j++)
    for (int b = 0; b < laps; b++) {
      const LapFinder::Curve* cb = f.lap_curve(j, b);
      if (cb && !cb->kink && cb->radius_cm > 0 && cb->speed_accel_cms > 0) {
        lean_sum += cb->radius_cm / (wide[j] ? p_.r56_cm : p_.r40_cm);
        ++lean_n;
      }
    }
  const float lean = lean_n ? static_cast<float>(lean_sum / lean_n) : 1.0f;
  std::vector<float> v(p, 0.0f);
  for (int j = 0; j < p; j++) {
    const float r = wide[j] ? p_.r56_cm : p_.r40_cm;
    float sum = 0;
    int n = 0;
    for (int b = 0; b < laps; b++)
      if (const LapFinder::Curve* cb = f.lap_curve(j, b)) {
        const float vr = steady(cb) * kRad * r;
        if (!cb->kink && cb->speed_accel_cms > 0 && lean_n)
          sum += 0.5f * (vr + cb->speed_accel_cms / lean);
        else
          sum += vr;
        ++n;
      }
    v[j] = n ? sum / n : 0;
  }

  // Which one-piece kinks are a switch's diverging route. Its S-bend reads
  // 29-30 deg (36.87 out, the car smears it), a lone R40 piece 21-23.5 (runs
  // 19, 22). An R40 piece running straight into the switch's back-bend reads
  // ~30 too (run 18: +30.0 / -29.7): a kink right after an opposite one that
  // reads like a switch is that R40 piece.
  auto kink_deg = [&](int j) {  // |angle| averaged over the laps
    float a = 0;
    int n = 0;
    for (int b = 0; b < laps; b++)
      if (const LapFinder::Curve* cb = f.lap_curve(j, b)) {
        a += std::fabs(cb->angle_deg);
        ++n;
      }
    return n ? a / n : 0.0f;
  };
  auto reads_switch = [&](int j) {
    return f.lap_curve(j)->kink && kink_deg(j) >= p_.switch_min_deg;
  };
  // filled once the piece count is checked (below); is_switch() runs later
  std::vector<bool> is_pair(p);
  auto is_switch = [&](int j) {
    const int jp = (j + p - 1) % p, jn = (j + 1) % p;
    const LapFinder::Curve* c = f.lap_curve(j);
    const LapFinder::Curve* cp = f.lap_curve(jp);
    const LapFinder::Curve* cn = f.lap_curve(jn);
    // likewise the R40 pieces right beside a junction (two switches' S-bends)
    if ((is_pair[jp] && cp->type != c->type) || (is_pair[jn] && cn->type != c->type)) return false;
    return reads_switch(j) && !(cp->type != c->type && reads_switch(jp));
  };

  // Pieces per curve. A lap turns by whole turns, so its pieces must add up
  // to 16 per turn. Where they do not, a curve was rounded the wrong way:
  // correct the one whose measured angle (mean over the laps kept) fits its
  // piece count worst, one piece at a time. E.g. a figure 8's junction driven
  // through both switches' diverging routes turns 45 deg but reads ~61 (the
  // switches' small opposite bends are shorter than the car and vanish), so
  // it rounds to 3 pieces and the lap to 17. Switch kinks stay 1 piece.
  std::vector<int> pieces(p);
  std::vector<float> resid(p);  // measured - drawn, in pieces, signed (left +)
  int sum = 0;
  for (int j = 0; j < p; j++) {
    const LapFinder::Curve* c = f.lap_curve(j);
    const int sg = c->type == SegType::CURVE_L ? 1 : -1;
    float a = 0;
    int n = 0;
    for (int b = 0; b < laps; b++)
      if (const LapFinder::Curve* cb = f.lap_curve(j, b)) {
        a += cb->angle_deg;
        ++n;
      }
    pieces[j] = c->pieces;
    resid[j] = (n ? a / n : c->angle_deg) / kPieceDeg - sg * c->pieces;
    sum += sg * c->pieces;
  }
  const std::vector<int> measured_pieces(pieces);
  // A curve between two kinks turning the other way is the junction (two
  // switches' S-bends): it reads more than it turns, so it is the one to
  // lose a piece, even when another curve fits its count worse. Driven the
  // other way round (run 26) the switch's back-bend eats the start of the
  // R56 behind it, which then reads short and would wrongly lose one.
  auto junction = [&](int j) {
    const LapFinder::Curve* c = f.lap_curve(j);
    const LapFinder::Curve* cp = f.lap_curve((j + p - 1) % p);
    const LapFinder::Curve* cn = f.lap_curve((j + 1) % p);
    return p >= 3 && !c->kink && c->pieces >= 2 && cp->kink && cn->kink && cp->type != c->type &&
           cn->type != c->type;
  };
  for (int guard = 0; guard < 4 && sum != 16 * f.turns(); guard++) {
    const int dir = sum < 16 * f.turns() ? 1 : -1;  // more left / more right
    // losing a piece (turning against dir) from the junction comes first, once
    auto first = [&](int k) {
      const int sg = f.lap_curve(k)->type == SegType::CURVE_L ? 1 : -1;
      return sg != dir && junction(k) && pieces[k] == measured_pieces[k];
    };
    int best = -1;
    for (int j = 0; j < p; j++) {
      const LapFinder::Curve* c = f.lap_curve(j);
      if (c->kink) continue;
      const int sg = c->type == SegType::CURVE_L ? 1 : -1;
      if (pieces[j] <= 1 && sg != dir) continue;  // would vanish
      if (best < 0) {
        best = j;
        continue;
      }
      const bool fj = first(j), fb = first(best);
      if ((fj && !fb) || (fj == fb && resid[j] * dir > resid[best] * dir)) best = j;
    }
    if (best < 0) break;
    const int sg = f.lap_curve(best)->type == SegType::CURVE_L ? 1 : -1;
    pieces[best] += sg * dir;
    resid[best] -= dir;
    sum += dir;
  }
  // A curve that had to lose a piece reads more than it turns: the figure 8's
  // junction, two switches' S-bends in a row (2 x 22.5 net, reads ~59).
  for (int j = 0; j < p; j++)
    is_pair[j] = !f.lap_curve(j)->kink && std::abs(pieces[j]) < std::abs(measured_pieces[j]);

  for (int j = 0; j < p; j++) {
    const LapFinder::Curve* c = f.lap_curve(j);
    const int jp = (j + p - 1) % p;
    const LapFinder::Curve* cp = f.lap_curve(jp);
    const bool opposite = c->type != cp->type;
    // speed on the straight: its neighbours', ignoring kinks if possible
    float vs;
    if (c->kink != cp->kink) vs = c->kink ? v[jp] : v[j];
    else vs = 0.5f * (v[j] + v[jp]);
    // The gap before curve j, averaged. The car smears each curve out
    // symmetrically (it turns from when its front reaches the curve until its
    // back leaves), so a curve's rate-weighted centre stays put: the straight
    // runs from the previous curve's centre + half its true duration to this
    // one's centre - half. (The start/end thresholds instead eat ~0.2-0.3 s of
    // every straight.) A curve's true duration is angle / steady rate; for
    // switches and the junction it is their path length / speed, since their
    // S-bends are much longer than their net angle (a switch: 28.6 cm for
    // 22.5 deg); a lone R40 piece likewise.
    auto duration = [&](int k, const LapFinder::Curve* x) -> float {
      const float r40 = p_.r40_cm * kRad;
      if (is_pair[k]) return kPairLenDeg * r40 / vs;
      if (x->kink) return (is_switch(k) ? kSwitchLenDeg : kPieceDeg) * r40 / vs;
      return steady(x) > 0 ? std::fabs(x->angle_deg) / steady(x) : 0.0f;
    };
    float gap_s = 0;
    int n = 0;
    for (int b = 0; b < laps; b++) {
      const LapFinder::Curve* cb = f.lap_curve(j, b);
      const LapFinder::Curve* pb = f.before(j, b);
      if (!cb || !pb) continue;
      if (cb->center_us && pb->center_us && vs > 0) {
        gap_s += std::max(0.0f, (cb->center_us - pb->center_us) * 1e-6f -
                                    0.5f * (duration(j, cb) + duration(jp, pb)));
      } else {
        gap_s += std::max<int64_t>(0, cb->t0_us - pb->t1_us) * 1e-6f;
      }
      ++n;
    }
    if (n) gap_s /= n;
    // The train is faster on straights than in the curves its speed is
    // measured in (they brake it): straights read ~12 % short (run 22:
    // 78 cm for 89.6, 22 for 25.6, 41-44 for 51.2).
    float len = gap_s * vs * p_.straight_speed_factor;
    // a valley split means exactly one straight piece the timing does not show
    if (c->valley_before) len = p_.piece_cm;
    // Between two curves turning opposite ways a straight piece leaves no trace
    // (the car spans it), so offer one there and let the loop closure size it.
    const bool flip = opposite;
    if (len > 0.3f * p_.piece_cm || c->valley_before || flip) {
      Elem s;
      s.len_cm = len;
      s.speed_cms = vs;
      s.min_pieces = c->valley_before ? 1 : 0;
      elems_.push_back(s);
    }
    Elem e;
    e.curve = true;
    e.wide = wide[j];
    e.kink = c->kink;
    e.sw = is_switch(j);
    e.pair = is_pair[j];
    // Driven from its branch (trailing), a switch comes right after the R40
    // piece that leads into the branch (run 22: R40 piece, switch); driven at
    // its points (facing), that piece follows it.
    e.trailing = e.sw && cp->kink && opposite && !is_switch(jp);
    e.pieces = pieces[j];
    e.seen_pieces = c->pieces;
    e.turn_deg = (c->type == SegType::CURVE_L ? 1 : -1) * pieces[j] * kPieceDeg;
    // a switch's branch nets one R40 piece but is an S-bend (see point_at)
    const float r = e.wide ? p_.r56_cm : p_.r40_cm;
    e.len_cm = (e.pair ? kPairLenDeg : e.sw ? kSwitchLenDeg : std::fabs(e.turn_deg)) * kRad * r;
    curve_elem_.push_back(int(elems_.size()));
    elems_.push_back(e);
  }

  // Close the loop: change the straights as little as possible (least squares)
  // so the lap ends where it started, then snap them to whole pieces. A
  // straight that would go negative is fixed at 0 and the rest solved again.
  float ex, ey;
  walk(&ex, &ey);
  std::vector<bool> fixed(elems_.size(), false);
  for (size_t i = 0; i < elems_.size(); i++) fixed[i] = elems_[i].min_pieces > 0;
  for (int iter = 0; iter < 4; iter++) {
    double a = 0, b = 0, d = 0;  // D D^T = [[a b][b d]]
    for (size_t i = 0; i < elems_.size(); i++) {
      if (elems_[i].curve || fixed[i]) continue;
      const double h = elems_[i].hdg_deg * kRad;
      a += std::cos(h) * std::cos(h);
      b += std::cos(h) * std::sin(h);
      d += std::sin(h) * std::sin(h);
    }
    const double det = a * d - b * b;
    if (det < 1e-3) break;  // all straights parallel: cannot close both ways
    const double lx = (d * -ex - b * -ey) / det;
    const double ly = (-b * -ex + a * -ey) / det;
    bool neg = false;
    for (size_t i = 0; i < elems_.size(); i++) {
      if (elems_[i].curve || fixed[i]) continue;
      const double h = elems_[i].hdg_deg * kRad;
      const double nl = elems_[i].len_cm + std::cos(h) * lx + std::sin(h) * ly;
      if (nl < 0) {
        elems_[i].len_cm = 0;
        fixed[i] = true;
        neg = true;
      } else {
        elems_[i].len_cm = float(nl);
      }
    }
    walk(&ex, &ey);
    if (!neg) break;
  }
  // Whole pieces: try rounding each free straight down or up and keep the
  // combination that closes best (with few straights; else plain rounding).
  // A curve only turns the vector of what follows, so the end point is a sum
  // of each straight's direction x length plus the curves' fixed part.
  std::vector<int> free_i;
  for (size_t i = 0; i < elems_.size(); i++)
    if (!elems_[i].curve && !fixed[i]) free_i.push_back(int(i));
  for (auto& e : elems_) {
    if (e.curve) continue;
    e.pieces = std::max(e.min_pieces, static_cast<int>(std::lround(e.len_cm / p_.piece_cm)));
  }
  if (!free_i.empty() && free_i.size() <= 12) {
    // end point with every free straight at 0, and each one's unit contribution
    std::vector<float> lo(free_i.size()), want(free_i.size());
    for (size_t k = 0; k < free_i.size(); k++) {
      want[k] = elems_[free_i[k]].len_cm / p_.piece_cm;
      lo[k] = std::floor(want[k]);
      elems_[free_i[k]].len_cm = 0;
    }
    for (auto& e : elems_)
      if (!e.curve && e.min_pieces > 0) e.len_cm = e.pieces * p_.piece_cm;
    float bx, by;
    walk(&bx, &by);
    float best = 1e9f;
    uint32_t best_m = 0;
    for (uint32_t m = 0; m < (1u << free_i.size()); m++) {
      float x = bx, y = by, dev = 0;
      for (size_t k = 0; k < free_i.size(); k++) {
        const float n = std::max(0.0f, lo[k] + ((m >> k) & 1));
        const float h = elems_[free_i[k]].hdg_deg * kRad;
        x += std::cos(h) * n * p_.piece_cm;
        y += std::sin(h) * n * p_.piece_cm;
        dev += (n - want[k]) * (n - want[k]);
      }
      // closing counts most; among equal closures the lengths nearest the timing
      const float d = x * x + y * y + 0.2f * dev * p_.piece_cm * p_.piece_cm;
      if (d < best - 1e-3f) {
        best = d;
        best_m = m;
      }
    }
    for (size_t k = 0; k < free_i.size(); k++)
      elems_[free_i[k]].pieces = int(std::max(0.0f, lo[k] + ((best_m >> k) & 1)));
  }
  for (auto& e : elems_)
    if (!e.curve) e.len_cm = e.pieces * p_.piece_cm;
  walk(&ex, &ey);
  closure_cm_ = std::sqrt(ex * ex + ey * ey);

  // Turn the drawing so its diameter (the two points furthest apart) lies
  // along x: the same layout then always looks the same, whatever curve the
  // lap happened to start at.
  std::vector<float> px, py;
  for (int i = 0; i < int(elems_.size()); i++) {
    const Elem& e = elems_[i];
    const int n = e.curve ? std::max(2, e.pieces * 2) : std::max(1, e.pieces);
    for (int k = 0; k < n; k++) {
      float qx, qy, qh;
      point_at(i, float(k) / n, &qx, &qy, &qh);
      px.push_back(qx);
      py.push_back(qy);
    }
  }
  float best = 0, ang = 0;
  for (size_t a = 0; a < px.size(); a++)
    for (size_t b = a + 1; b < px.size(); b++) {
      const float dx = px[b] - px[a], dy = py[b] - py[a];
      const float d2 = dx * dx + dy * dy;
      if (d2 > best) {
        best = d2;
        ang = std::atan2(dy, dx) / kRad;
      }
    }
  diameter_cm_ = std::sqrt(best);
  if (ang > 90) ang -= 180;
  if (ang <= -90) ang += 180;
  rot_deg_ = -ang;
  walk(&ex, &ey);
  return true;
}

void TrackMap::reversed(TrackMap* out) const {
  out->p_ = p_;
  out->clear();
  out->rot_deg_ = rot_deg_ + 180.0f;
  out->closure_cm_ = closure_cm_;
  out->diameter_cm_ = diameter_cm_;
  for (int i = int(elems_.size()) - 1; i >= 0; i--) {
    Elem e = elems_[i];
    e.turn_deg = -e.turn_deg;
    if (e.sw) e.trailing = !e.trailing;
    if (e.curve) out->curve_elem_.push_back(int(out->elems_.size()));
    out->elems_.push_back(e);
  }
  float ex, ey;
  out->walk(&ex, &ey);
}

void TrackMap::started_at(int j, float rot_deg, TrackMap* out) const {
  out->p_ = p_;
  out->clear();
  out->rot_deg_ = rot_deg;
  out->closure_cm_ = closure_cm_;
  out->diameter_cm_ = diameter_cm_;
  const int n = int(elems_.size());
  const int st = straight_before(j), first = st >= 0 ? st : std::max(0, curve_elem(j));
  for (int i = 0; i < n; i++) {
    const Elem& e = elems_[(first + i) % n];
    if (e.curve) out->curve_elem_.push_back(i);
    out->elems_.push_back(e);
  }
  float ex, ey;
  out->walk(&ex, &ey);
}

// "map <n> <rot> <closure> <diameter>", then one "e ..." line per element.
void TrackMap::save(std::string* out) const {
  char b[160];
  snprintf(b, sizeof b, "map %d %.3f %.2f %.2f\n", int(elems_.size()), rot_deg_, closure_cm_,
           diameter_cm_);
  *out += b;
  for (const Elem& e : elems_) {
    snprintf(b, sizeof b, "e %d %d %d %d %d %d %d %d %.3f %.3f %.2f %d\n", e.curve, e.wide, e.kink,
             e.sw, e.pair, e.trailing, e.pieces, e.seen_pieces, e.turn_deg, e.len_cm, e.speed_cms,
             e.min_pieces);
    *out += b;
  }
}

namespace {
// the next line of *p (without the newline); false at the end
bool next_line(const char** p, std::string* line) {
  const char* s = *p;
  if (!*s) return false;
  const char* e = s;
  while (*e && *e != '\n') ++e;
  line->assign(s, e - s);
  *p = *e ? e + 1 : e;
  return true;
}
}  // namespace

void TrackMap::set_elems(const std::vector<Elem>& elems, float rot_deg) {
  clear();
  rot_deg_ = rot_deg;
  for (Elem e : elems) {
    const float r = e.wide ? p_.r56_cm : p_.r40_cm;
    if (!e.curve) e.len_cm = e.pieces * p_.piece_cm;
    else e.len_cm = (e.pair ? kPairLenDeg : e.sw ? kSwitchLenDeg : std::fabs(e.turn_deg)) * kRad * r;
    if (e.curve) curve_elem_.push_back(int(elems_.size()));
    elems_.push_back(e);
  }
  float ex, ey;
  walk(&ex, &ey);
  closure_cm_ = std::sqrt(ex * ex + ey * ey);
  std::vector<float> px, py;
  for (int i = 0; i < int(elems_.size()); i++) {
    const int n = elems_[i].curve ? std::max(2, elems_[i].pieces * 2) : std::max(1, elems_[i].pieces);
    for (int k = 0; k < n; k++) {
      float qx, qy, qh;
      point_at(i, float(k) / n, &qx, &qy, &qh);
      px.push_back(qx);
      py.push_back(qy);
    }
  }
  float best = 0;
  for (size_t a = 0; a < px.size(); a++)
    for (size_t b = a + 1; b < px.size(); b++)
      best = std::max(best, (px[b] - px[a]) * (px[b] - px[a]) + (py[b] - py[a]) * (py[b] - py[a]));
  diameter_cm_ = std::sqrt(best);
}

bool TrackMap::load(const char** p) {
  clear();
  std::string line;
  int n = 0;
  if (!next_line(p, &line) ||
      sscanf(line.c_str(), "map %d %f %f %f", &n, &rot_deg_, &closure_cm_, &diameter_cm_) != 4 ||
      n <= 0 || n > 400)
    return false;
  for (int i = 0; i < n; i++) {
    Elem e;
    int c, w, k, sw, pr, tr;
    if (!next_line(p, &line) ||
        sscanf(line.c_str(), "e %d %d %d %d %d %d %d %d %f %f %f %d", &c, &w, &k, &sw, &pr, &tr,
               &e.pieces, &e.seen_pieces, &e.turn_deg, &e.len_cm, &e.speed_cms,
               &e.min_pieces) != 12) {
      clear();
      return false;
    }
    e.curve = c, e.wide = w, e.kink = k, e.sw = sw, e.pair = pr, e.trailing = tr;
    if (e.curve) curve_elem_.push_back(int(elems_.size()));
    elems_.push_back(e);
  }
  float ex, ey;
  walk(&ex, &ey);
  return true;
}

}  // namespace tracking
