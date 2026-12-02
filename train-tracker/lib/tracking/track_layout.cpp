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

void TrackLayout::add(const TrackMap& m, uint32_t stamp) {
  if (!m.valid()) return;
  const int i = find(m);
  if (i >= 0) {
    r_[i].map = m;
    r_[i].stamp = stamp;
  } else {
    if (int(r_.size()) >= p_.max_routes) {
      // drop the route found longest ago (never the reference while it is in use)
      int old = 0;
      for (int k = 1; k < int(r_.size()); k++)
        if (r_[k].stamp < r_[old].stamp) old = k;
      r_.erase(r_.begin() + old);
    }
    Route r;
    r.map = m;
    r.sig = signature(m);
    r.stamp = stamp;
    r_.push_back(r);
  }
  // Each rebuild lays a route out afresh (its own start and rotation), so
  // place everything again from the first route on.
  place_all();
  update_frame();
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

}  // namespace tracking
