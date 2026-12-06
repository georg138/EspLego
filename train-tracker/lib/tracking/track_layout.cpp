#include "track_layout.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace tracking {
namespace {
constexpr float kRad = 3.14159265f / 180.0f;
}

void TrackLayout::clear() {
  r_.clear();
  merged_.clear();
  graph_.clear();
  graph_lines_.clear();
  ref_ = -1;
  rot_ = 0;
  min_x_ = min_y_ = max_x_ = max_y_ = 0;
}

std::vector<int> TrackLayout::curves(const TrackMap& m) {
  std::vector<int> v;
  const auto& E = m.elems();
  for (int i = 0; i < int(E.size()); i++)
    if (E[i].curve) v.push_back(i);
  return v;
}

TrackLayout::Key TrackLayout::key(const TrackMap::Elem& e) {
  return {e.turn_deg >= 0 ? 1 : -1, e.pieces, e.kink};
}

std::string TrackLayout::signature(const TrackMap& m) {
  std::vector<std::string> t;
  for (int i : curves(m)) {
    const auto& e = m.elems()[i];
    char b[16];
    snprintf(b, sizeof b, "%c%d%s", e.turn_deg >= 0 ? 'L' : 'R', e.pieces, e.kink ? "k" : "");
    t.push_back(b);
  }
  // the lap may start at any of its curves: take the smallest rotation
  std::string best;
  for (size_t r = 0; r < t.size(); r++) {
    std::string s;
    for (size_t k = 0; k < t.size(); k++) s += t[(r + k) % t.size()] + " ";
    if (r == 0 || s < best) best = s;
  }
  return best;
}

int TrackLayout::find(const TrackMap& m) const {
  const std::string s = signature(m);
  for (int i = 0; i < int(r_.size()); i++)
    if (r_[i].sig == s) return i;
  return -1;
}

int TrackLayout::placed_count() const {
  int n = 0;
  for (const auto& r : r_) n += r.placed;
  return n;
}

TrackLayout::AddResult TrackLayout::add(const TrackMap& m, uint32_t stamp) {
  if (!m.valid()) return REFRESHED;
  int i = find(m);
  if (i >= 0) {
    r_[i].map = m;
    r_[i].stamp = stamp;
    ++r_[i].seen;
    rebuild();
    return r_[i].placed ? REFRESHED : UNPLACED;
  }
  TrackMap rev;
  m.reversed(&rev);
  i = find(rev);
  if (i >= 0) {  // driven the other way round: the map stays as it was
    r_[i].stamp = stamp;
    ++r_[i].seen;
    return r_[i].placed ? REFRESHED : UNPLACED;
  }
  // a new reading: placed (either way round), on a route's track already?
  const TrackMap* keep = &m;
  const TrackMap* const variants[] = {&m, &rev};
  bool placed = false;
  for (const TrackMap* v : variants) {
    Route b;
    b.map = *v;
    // onto each route in turn: lying on the very route it was placed by
    for (int ai = 0; ai < int(r_.size()); ai++) {
      if (!r_[ai].placed || !place(b, r_[ai])) continue;
      if (!placed) keep = v;  // the first direction that places it
      placed = true;
      if (lies_on(b, ai)) {
        r_[ai].stamp = stamp;
        ++r_[ai].seen;
        return REFRESHED;
      }
    }
  }
  if (int(r_.size()) >= p_.max_routes) {
    // room from the unplaced route found longest ago; placed ones carry the
    // layout (the graph is built from them) and are never dropped
    int old = -1;
    for (int k = 0; k < int(r_.size()); k++)
      if (!r_[k].placed && (old < 0 || r_[k].stamp < r_[old].stamp)) old = k;
    if (old < 0) return FULL;
    r_.erase(r_.begin() + old);
  }
  Route r;
  r.map = *keep;
  r.sig = signature(*keep);
  r.stamp = stamp;
  r_.push_back(r);
  rebuild();
  return r_.back().placed ? ADDED : UNPLACED;
}

void TrackLayout::rebuild() {
  // Each rebuild lays a route out afresh (its own start and rotation), so
  // place everything again from the first route on.
  place_all();
  update_frame();
  merge();
  std::vector<TrackGraph::RouteView> views;
  for (const auto& r : r_)
    if (r.placed) views.push_back({&r.map, r.c, r.s, r.tx, r.ty});
  graph_.build(views);
  graph_lines_.clear();
  const float c = std::cos(rot_), s = std::sin(rot_);
  graph_.lines([&](float x0, float y0, float x1, float y1, TrackGraph::Kind k) {
    graph_lines_.push_back({c * x0 - s * y0, s * x0 + c * y0, c * x1 - s * y1, s * x1 + c * y1,
                            Kind(k)});
  });
}

// Longest run of curves in a row that b shares with a (both cyclic); its
// curves' start and end points, a's mapped to the layout frame, give the
// rotation + shift that brings b onto a (2D least squares).
bool TrackLayout::place(Route& b, const Route& a) {
  const std::vector<int> ca = curves(a.map), cb = curves(b.map);
  const int na = int(ca.size()), nb = int(cb.size());
  if (!na || !nb) return false;
  const auto& A = a.map.elems();
  const auto& B = b.map.elems();
  int best = 0, bi = 0, bj = 0;
  for (int i = 0; i < na; i++)
    for (int j = 0; j < nb; j++) {
      int k = 0;
      while (k < std::min(na, nb) && key(A[ca[(i + k) % na]]) == key(B[cb[(j + k) % nb]])) ++k;
      if (k > best) {
        best = k;
        bi = i;
        bj = j;
      }
    }
  if (best < p_.min_shared) return false;

  std::vector<float> px, py, qx, qy;
  for (int k = 0; k < best; k++) {
    const int ea = ca[(bi + k) % na], eb = cb[(bj + k) % nb];
    for (float t : {0.0f, 1.0f}) {
      float x, y, h;
      a.map.point_at(ea, t, &x, &y, &h);
      px.push_back(a.c * x - a.s * y + a.tx);
      py.push_back(a.s * x + a.c * y + a.ty);
      b.map.point_at(eb, t, &x, &y, &h);
      qx.push_back(x);
      qy.push_back(y);
    }
  }
  const int n = int(px.size());
  float cpx = 0, cpy = 0, cqx = 0, cqy = 0;
  for (int k = 0; k < n; k++) {
    cpx += px[k]; cpy += py[k]; cqx += qx[k]; cqy += qy[k];
  }
  cpx /= n; cpy /= n; cqx /= n; cqy /= n;
  float dot = 0, cross = 0, span = 0;
  for (int k = 0; k < n; k++) {
    const float ax = px[k] - cpx, ay = py[k] - cpy, bx = qx[k] - cqx, by = qy[k] - cqy;
    dot += bx * ax + by * ay;
    cross += bx * ay - by * ax;
    span = std::max(span, std::hypot(ax, ay));
  }
  if (2 * span < p_.min_span_cm) return false;
  const float th = std::atan2(cross, dot);
  const float c = std::cos(th), s = std::sin(th);
  const float tx = cpx - (c * cqx - s * cqy), ty = cpy - (s * cqx + c * cqy);
  float err = 0;
  for (int k = 0; k < n; k++) {
    const float dx = c * qx[k] - s * qy[k] + tx - px[k];
    const float dy = s * qx[k] + c * qy[k] + ty - py[k];
    err += dx * dx + dy * dy;
  }
  if (std::sqrt(err / n) > p_.max_fit_cm) return false;
  b.c = c;
  b.s = s;
  b.tx = tx;
  b.ty = ty;
  b.placed = true;
  return true;
}

void TrackLayout::place_all() {
  for (auto& r : r_) r.placed = false;
  ref_ = r_.empty() ? -1 : 0;
  if (ref_ < 0) return;
  Route& ref = r_[ref_];
  ref.placed = true;
  ref.c = 1;
  ref.s = ref.tx = ref.ty = 0;
  for (bool changed = true; changed;) {
    changed = false;
    for (auto& b : r_) {
      if (b.placed) continue;
      for (const auto& a : r_)
        if (a.placed && &a != &b && place(b, a)) {
          changed = true;
          break;
        }
    }
  }
}

void TrackLayout::layout_to_display(float x, float y, float hdg, float* dx, float* dy,
                                    float* dhdg) const {
  const float c = std::cos(rot_), s = std::sin(rot_);
  *dx = c * x - s * y;
  *dy = s * x + c * y;
  *dhdg = hdg + rot_ / kRad;
}

void TrackLayout::display_to_layout(float dx, float dy, float* x, float* y) const {
  const float c = std::cos(rot_), s = std::sin(rot_);
  *x = c * dx + s * dy;
  *y = -s * dx + c * dy;
}

void TrackLayout::to_display(int r, float x, float y, float hdg, float* dx, float* dy,
                             float* dhdg) const {
  const Route& R = r_[r];
  const float lx = R.c * x - R.s * y + R.tx, ly = R.s * x + R.c * y + R.ty;
  const float c = std::cos(rot_), s = std::sin(rot_);
  *dx = c * lx - s * ly;
  *dy = s * lx + c * ly;
  *dhdg = hdg + (std::atan2(R.s, R.c) + rot_) / kRad;
}

// Turn the layout so its diameter (two points furthest apart) lies along x,
// and find its bounding box in that frame.
void TrackLayout::update_frame() {
  std::vector<float> xs, ys;
  for (const auto& R : r_) {
    if (!R.placed) continue;
    const auto& E = R.map.elems();
    for (int i = 0; i < int(E.size()); i++) {
      const int n = E[i].curve ? std::max(2, E[i].pieces * 2) : std::max(1, E[i].pieces);
      for (int k = 0; k < n; k++) {
        float x, y, h;
        R.map.point_at(i, float(k) / n, &x, &y, &h);
        xs.push_back(R.c * x - R.s * y + R.tx);
        ys.push_back(R.s * x + R.c * y + R.ty);
      }
    }
  }
  rot_ = 0;
  min_x_ = min_y_ = max_x_ = max_y_ = 0;
  if (xs.empty()) return;
  float best = -1, ang = 0;
  for (size_t a = 0; a < xs.size(); a++)
    for (size_t b = a + 1; b < xs.size(); b++) {
      const float dx = xs[b] - xs[a], dy = ys[b] - ys[a], d2 = dx * dx + dy * dy;
      if (d2 > best) {
        best = d2;
        ang = std::atan2(dy, dx);
      }
    }
  if (ang > 1.5708f) ang -= 3.14159265f;
  if (ang <= -1.5708f) ang += 3.14159265f;
  rot_ = -ang;
  const float c = std::cos(rot_), s = std::sin(rot_);
  min_x_ = min_y_ = 1e9f;
  max_x_ = max_y_ = -1e9f;
  for (size_t k = 0; k < xs.size(); k++) {
    const float x = c * xs[k] - s * ys[k], y = s * xs[k] + c * ys[k];
    min_x_ = std::min(min_x_, x);
    max_x_ = std::max(max_x_, x);
    min_y_ = std::min(min_y_, y);
    max_y_ = std::max(max_y_, y);
  }
}

// Draw the placed routes one after the other, each only where it is not on
// track already drawn: sampled every merge_step_cm, a sample within merge_cm
// of an earlier route's sample with the same heading (either direction) is
// shared track. What is left of later routes are the branches.
void TrackLayout::merge() {
  merged_.clear();
  struct P {
    float x, y, h;  // display frame, heading in deg
    Kind kind;
  };
  std::vector<P> done;
  auto kind_of = [](const TrackMap::Elem& e) {
    if (!e.curve) return STRAIGHT;
    if (e.sw || e.pair) return SWITCH;
    return e.wide ? R56 : R40;
  };
  // Routes with fewer switches first: a switch's diverging route shares its
  // points with the straight route, so drawn first it would hide part of the
  // straight track (the figure 8's lower loop at the junction); drawn later
  // it only adds the branch.
  std::vector<int> order;
  for (int r = 0; r < int(r_.size()); r++)
    if (r_[r].placed) order.push_back(r);
  auto switches = [&](int r) {
    int n = 0;
    for (const auto& e : r_[r].map.elems()) n += e.sw + 2 * e.pair;
    return n;
  };
  std::stable_sort(order.begin(), order.end(),
                   [&](int a, int b) { return switches(a) < switches(b); });
  for (int r : order) {
    std::vector<P> pts;
    const auto& E = r_[r].map.elems();
    for (int i = 0; i < int(E.size()); i++) {
      if (E[i].len_cm <= 0) continue;
      const int n = std::max(1, int(std::ceil(E[i].len_cm / p_.merge_step_cm)));
      for (int k = pts.empty() ? 0 : 1; k <= n; k++) {
        float x, y, h, dx, dy, dh;
        r_[r].map.point_at(i, float(k) / n, &x, &y, &h);
        to_display(r, x, y, h, &dx, &dy, &dh);
        pts.push_back({dx, dy, dh, kind_of(E[i])});
      }
    }
    std::vector<bool> shared(pts.size(), false);
    for (size_t i = 0; i < pts.size(); i++)
      for (const auto& d : done) {
        if (std::fabs(d.x - pts[i].x) > p_.merge_cm || std::fabs(d.y - pts[i].y) > p_.merge_cm)
          continue;
        float dh = std::fmod(std::fabs(d.h - pts[i].h), 180.0f);
        dh = std::min(dh, 180.0f - dh);
        if (std::hypot(d.x - pts[i].x, d.y - pts[i].y) <= p_.merge_cm && dh <= p_.merge_deg) {
          shared[i] = true;
          break;
        }
      }
    for (size_t i = 1; i < pts.size(); i++)
      if (!(shared[i - 1] && shared[i]))
        merged_.push_back({pts[i - 1].x, pts[i - 1].y, pts[i].x, pts[i].y, pts[i].kind});
    done.insert(done.end(), pts.begin(), pts.end());
  }
}

bool TrackLayout::lies_on(const Route& b, int ri) const {
  // b's track every merge_step_cm, layout frame
  struct P { float x, y, h; };
  auto sample = [&](const Route& r, std::vector<P>* out) {
    const auto& E = r.map.elems();
    for (int i = 0; i < int(E.size()); i++) {
      if (E[i].len_cm <= 0) continue;
      const int n = std::max(1, int(std::ceil(E[i].len_cm / p_.merge_step_cm)));
      for (int k = 0; k < n; k++) {
        float x, y, h;
        r.map.point_at(i, float(k) / n, &x, &y, &h);
        out->push_back({r.c * x - r.s * y + r.tx, r.s * x + r.c * y + r.ty,
                        h + std::atan2(r.s, r.c) / kRad});
      }
    }
  };
  std::vector<P> pb;
  sample(b, &pb);
  if (pb.empty()) return false;
  {
    std::vector<P> pa;
    sample(r_[ri], &pa);
    int on = 0;
    for (const P& q : pb)
      for (const P& o : pa) {
        if (std::fabs(o.x - q.x) > p_.on_cm || std::fabs(o.y - q.y) > p_.on_cm) continue;
        float dh = std::fmod(std::fabs(o.h - q.h), 360.0f);
        dh = std::min(dh, 360.0f - dh);
        if (std::hypot(o.x - q.x, o.y - q.y) <= p_.on_cm && dh <= p_.merge_deg) {
          ++on;
          break;
        }
      }
    return on >= p_.on_share * pb.size();
  }
}

// "layout 1 <routes>", then per route "route <stamp>" and its map.
std::string TrackLayout::save() const {
  std::string out;
  char b[64];
  snprintf(b, sizeof b, "layout 1 %d\n", int(r_.size()));
  out += b;
  for (const Route& r : r_) {
    snprintf(b, sizeof b, "route %u %d\n", unsigned(r.stamp), r.seen);
    out += b;
    r.map.save(&out);
  }
  return out;
}

bool TrackLayout::load(const std::string& text) {
  clear();
  const char* p = text.c_str();
  int ver = 0, n = 0, used = 0;
  if (sscanf(p, "layout %d %d\n%n", &ver, &n, &used) != 2 || ver != 1 || n < 0 ||
      n > p_.max_routes || used <= 0)
    return false;
  p += used;
  for (int i = 0; i < n; i++) {
    unsigned stamp = 0;
    int seen = 1;
    used = 0;
    if (sscanf(p, "route %u %d\n%n", &stamp, &seen, &used) != 2 || used <= 0) {
      clear();
      return false;
    }
    p += used;
    Route r;
    if (!r.map.load(&p)) {
      clear();
      return false;
    }
    r.sig = signature(r.map);
    r.stamp = stamp;
    r.seen = seen;
    r_.push_back(r);
  }
  rebuild();
  return true;
}

}  // namespace tracking
