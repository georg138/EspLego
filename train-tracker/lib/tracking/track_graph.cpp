#include "track_graph.h"

#include <algorithm>
#include <cmath>

namespace tracking {
namespace {
constexpr float kRad = 3.14159265f / 180.0f;
constexpr float kPiece = 12.8f;         // one straight piece
constexpr float kSwitchLen = 25.6f;     // a switch's straight route (32 studs)
constexpr float kR40 = 32.0f;
constexpr float kOut = 36.8699f, kBack = kOut - 22.5f;  // diverging S-bend

float wrap180(float a) {
  while (a > 180) a -= 360;
  while (a <= -180) a += 360;
  return a;
}

// Advance (x, y, h) along an arc (turn 0: straight of len).
void step(float* x, float* y, float* h, float len, float turn, float r) {
  if (turn == 0) {
    *x += std::cos(*h * kRad) * len;
    *y += std::sin(*h * kRad) * len;
    return;
  }
  const float sg = turn > 0 ? 1.0f : -1.0f, a0 = *h * kRad, a1 = (*h + turn) * kRad;
  *x += sg * r * (std::sin(a1) - std::sin(a0));
  *y -= sg * r * (std::cos(a1) - std::cos(a0));
  *h += turn;
}

// A placed route with its arc length, in the layout frame.
struct Geo {
  const TrackMap* m;
  float c, s, tx, ty;
  std::vector<float> cum;  // start of each element
  float len = 0;
  void init() {
    cum.clear();
    len = 0;
    for (const auto& e : m->elems()) {
      cum.push_back(len);
      len += std::max(0.0f, e.len_cm);
    }
  }
  int elem_at(float s, float* t) const {
    s = std::fmod(s, len);
    if (s < 0) s += len;
    int i = int(std::upper_bound(cum.begin(), cum.end(), s) - cum.begin()) - 1;
    i = std::max(0, std::min(int(cum.size()) - 1, i));
    const float el = m->elems()[i].len_cm;
    *t = el > 0 ? (s - cum[i]) / el : 0;
    return i;
  }
  void pose(int i, float t, float* x, float* y, float* h) const {
    float mx, my, mh;
    m->point_at(i, t, &mx, &my, &mh);
    *x = c * mx - s * my + tx;
    *y = s * mx + c * my + ty;
    *h = mh + std::atan2(s, c) / kRad;
  }
  // How far the track from s on (dir +1) or back (-1) stays straight.
  float straight_from(float s, int dir) const {
    float t;
    int i = elem_at(s + dir * 0.05f, &t);  // the side looked along (s may sit on a boundary)
    const int n = int(cum.size());
    float run = 0;
    for (int k = 0; k < n && !m->elems()[i].curve; k++) {
      const float el = std::max(0.0f, m->elems()[i].len_cm);
      run += el * (k == 0 ? (dir > 0 ? 1 - t : t) : 1);
      i = (i + dir + n) % n;
    }
    return run;
  }
  void pose_s(float s, float* x, float* y, float* h) const {
    float t;
    const int i = elem_at(s, &t);
    pose(i, t, x, y, h);
  }
};

struct Event {
  float s_in, s_out;
  int sw, port_in, port_out;
};

// Pieces of route g from arc length s0 to s1 (s1 may pass the lap's end),
// element by element; elements cut at s0 / s1 contribute their part.
std::vector<TrackGraph::Piece> extract(const Geo& g, float s0, float s1) {
  std::vector<TrackGraph::Piece> out;
  const auto& E = g.m->elems();
  const int n = int(E.size());
  float t;
  int i = g.elem_at(s0, &t);
  float s = s0;
  for (int guard = 0; s < s1 - 0.05f && guard < 2 * n + 2; guard++) {
    const auto& e = E[i];
    const float el = std::max(0.0f, e.len_cm);
    const float take = std::min(el * (1 - t), s1 - s);
    if (take > 0.05f) {
      TrackGraph::Piece p;
      p.len_cm = take;
      if (e.curve) {
        p.turn_deg = e.turn_deg * (el > 0 ? take / el : 0);
        p.r_cm = e.wide ? 44.8f : kR40;
        p.kind = (e.sw || e.pair) ? TrackGraph::SWITCH : e.wide ? TrackGraph::R56 : TrackGraph::R40;
      }
      if (!out.empty() && p.turn_deg == 0 && out.back().turn_deg == 0)
        out.back().len_cm += p.len_cm;
      else
        out.push_back(p);
    }
    s += std::max(0.0f, el * (1 - t));
    i = (i + 1) % n;
    t = 0;
  }
  return out;
}

void walk(const std::vector<TrackGraph::Piece>& ps, float* x, float* y, float* h) {
  for (const auto& p : ps) step(x, y, h, p.len_cm, p.turn_deg, p.r_cm);
}
}  // namespace

void TrackGraph::clear() {
  sw_.clear();
  runs_.clear();
}

void TrackGraph::port_pose(const Switch& s, int port, float* x, float* y, float* h) {
  *x = s.x;
  *y = s.y;
  float hh = s.th;
  if (port == 0) {
    *h = s.th + 180;
    return;
  }
  if (port == 1) {
    step(x, y, &hh, kSwitchLen, 0, 0);
  } else {
    step(x, y, &hh, kOut * kRad * kR40, s.side * kOut, kR40);
    step(x, y, &hh, kBack * kRad * kR40, -s.side * kBack, kR40);
  }
  *h = hh;
}

bool TrackGraph::connected(int sw, int port) const {
  for (const auto& r : runs_)
    if ((r.a == sw && r.pa == port) || (r.b == sw && r.pb == port)) return true;
  return false;
}

int TrackGraph::unexplored() const {
  int n = 0;
  for (int k = 0; k < int(sw_.size()); k++)
    for (int port = 0; port < 3; port++) n += !connected(k, port);
  return n;
}

void TrackGraph::build(const std::vector<RouteView>& routes) {
  clear();
  std::vector<Geo> geo;
  for (const auto& r : routes) {
    if (!r.map || !r.map->valid()) continue;
    Geo g{r.map, r.c, r.s, r.tx, r.ty, {}, 0};
    g.init();
    if (g.len > 0) geo.push_back(g);
  }
  std::vector<std::vector<Event>> ev(geo.size());

  // 1. Switches driven through their diverging route, merged by place.
  auto add_switch = [&](float x, float y, float th, int side) {
    for (int k = 0; k < int(sw_.size()); k++) {
      Switch& s = sw_[k];
      if (s.side == side && std::hypot(s.x - x, s.y - y) < p_.merge_cm &&
          std::fabs(wrap180(s.th - th)) < p_.merge_deg) {
        const float w = 1.0f / (s.seen + 1);
        s.x += w * (x - s.x);
        s.y += w * (y - s.y);
        s.th += w * wrap180(th - s.th);
        ++s.seen;
        return k;
      }
    }
    Switch s;
    s.x = x;
    s.y = y;
    s.th = th;
    s.side = side;
    s.seen = 1;
    sw_.push_back(s);
    return int(sw_.size()) - 1;
  };
  for (int r = 0; r < int(geo.size()); r++) {
    const Geo& g = geo[r];
    const auto& E = g.m->elems();
    for (int i = 0; i < int(E.size()); i++) {
      const auto& e = E[i];
      if (!e.sw && !e.pair) continue;
      const float s0 = g.cum[i], len = e.len_cm;
      const int sg = e.turn_deg >= 0 ? 1 : -1;
      float x, y, h;
      if (e.pair) {  // trailing switch then facing switch, points to points
        g.pose(i, 0.5f, &x, &y, &h);
        ev[r].push_back({s0, s0 + len / 2, add_switch(x, y, h + 180, -sg), 2, 0});
        ev[r].push_back({s0 + len / 2, s0 + len, add_switch(x, y, h, sg), 0, 2});
      } else if (e.trailing) {
        g.pose(i, 1.0f, &x, &y, &h);
        ev[r].push_back({s0, s0 + len, add_switch(x, y, h + 180, -sg), 2, 0});
      } else {
        g.pose(i, 0.0f, &x, &y, &h);
        ev[r].push_back({s0, s0 + len, add_switch(x, y, h, sg), 0, 2});
      }
    }
  }
  if (sw_.empty()) {
    // no switches: every route is a loop of its own
    for (const auto& g : geo) {
      Run run;
      run.loop = true;
      g.pose(0, 0, &run.x0, &run.y0, &run.h0);
      run.pieces = extract(g, 0, g.len);
      run.seen = 1;
      runs_.push_back(run);
    }
    return;
  }

  // Two switches whose toes are close with their axes opposite are joined
  // points to points (the figure 8's junction): one toe, in the middle.
  // Before looking for straight passes: those go right through that toe.
  for (int a = 0; a < int(sw_.size()); a++)
    for (int b = a + 1; b < int(sw_.size()); b++) {
      Switch& A = sw_[a];
      Switch& B = sw_[b];
      if (std::hypot(A.x - B.x, A.y - B.y) < p_.merge_cm &&
          std::fabs(wrap180(A.th - B.th - 180)) < p_.merge_deg) {
        const float mx = 0.5f * (A.x + B.x), my = 0.5f * (A.y + B.y);
        const float th = A.th + 0.5f * wrap180(B.th + 180 - A.th);
        A.x = B.x = mx;
        A.y = B.y = my;
        A.th = th;
        B.th = th + 180;
      }
    }

  // 2. Passing a switch straight through: the route goes by its toe in line
  //    with its axis (facing) or against it (trailing), and stays straight
  //    for the switch's length.
  for (int r = 0; r < int(geo.size()); r++) {
    const Geo& g = geo[r];
    for (int k = 0; k < int(sw_.size()); k++) {
      const Switch& S = sw_[k];
      float best_d = 1e9f, best_s = 0, last_s = -1e9f;
      int best_dir = 0;
      auto flush = [&]() {
        if (best_dir == 0) return;
        // on an element boundary if it is that close (samples are 2 cm apart)
        float s_toe = best_s;
        for (float c : g.cum)
          for (float cc : {c, c + g.len})
            if (std::fabs(s_toe - cc) < 3.0f) s_toe = cc;
        bool taken = false;  // a pass through its diverging route right here
        for (const auto& e : ev[r])
          if (e.sw == k && e.s_in < s_toe + 15 && e.s_out > s_toe - 15) taken = true;
        // it runs on along the switch's straight route (half a piece is
        // enough: the route's own straights may be a piece off)
        float x, y, h;
        const float probe = kPiece / 2;
        g.pose_s(best_dir > 0 ? s_toe + probe : s_toe - probe, &x, &y, &h);
        // off the switch's axis line (along it the toe may be a few cm off,
        // averaged from routes whose straights disagree by a piece)
        const float off = -(x - S.x) * std::sin(S.th * kRad) + (y - S.y) * std::cos(S.th * kRad);
        if (!taken && std::fabs(off) < 4.0f) {
          // the switch's straight route, but not into a curve where the
          // route's own straights came out a piece short
          const float len = std::min(kSwitchLen, g.straight_from(s_toe, best_dir));
          if (best_dir > 0) ev[r].push_back({s_toe, s_toe + len, k, 0, 1});
          else ev[r].push_back({s_toe - len, s_toe, k, 1, 0});
        }
        best_d = 1e9f;
        best_dir = 0;
      };
      for (float s = 0; s < g.len; s += 2.0f) {
        // not inside a diverging route (a switch's S-bend starts at its toe
        // and runs close to a neighbour's toe for a few cm)
        bool inside = false;
        for (const auto& e : ev[r])
          if (s > e.s_in + 1.0f && s < e.s_out - 1.0f) inside = true;
        if (inside) continue;
        float x, y, h;
        g.pose_s(s, &x, &y, &h);
        const float d = std::hypot(x - S.x, y - S.y);
        if (d > p_.pass_cm) continue;
        int dir = 0;
        if (std::fabs(wrap180(h - S.th)) < p_.pass_deg) dir = 1;
        else if (std::fabs(wrap180(h - S.th - 180)) < p_.pass_deg) dir = -1;
        if (!dir) continue;
        if (s - last_s > 20) flush();
        last_s = s;
        if (d < best_d) {
          best_d = d;
          best_s = s;
          best_dir = dir;
        }
      }
      flush();
    }
  }

  // Cuts found a few cm off an element boundary (a toe placed from slightly
  // misaligned routes) would clip a curve: snap them to it.
  for (int r = 0; r < int(geo.size()); r++)
    for (auto& e : ev[r])
      for (float* sp : {&e.s_in, &e.s_out}) {
        const float L = geo[r].len;
        for (float c : geo[r].cum)
          for (float cc : {c, c + L, c - L})
            if (std::fabs(*sp - cc) < 6.0f) *sp = cc;
      }

  // 3. Cut every route at its switch passes; the pieces between are runs.
  for (int r = 0; r < int(geo.size()); r++) {
    const Geo& g = geo[r];
    auto& E = ev[r];
    if (E.empty()) {
      Run run;
      run.loop = true;
      g.pose(0, 0, &run.x0, &run.y0, &run.h0);
      run.pieces = extract(g, 0, g.len);
      run.seen = 1;
      runs_.push_back(run);
      continue;
    }
    std::sort(E.begin(), E.end(), [](const Event& a, const Event& b) { return a.s_in < b.s_in; });
    for (size_t k = 0; k < E.size(); k++) {
      const Event& a = E[k];
      const Event& b = E[(k + 1) % E.size()];
      const float s1 = b.s_in + (k + 1 == E.size() ? g.len : 0);
      std::vector<Piece> ps = extract(g, a.s_out, std::max(a.s_out, s1));
      ps.erase(std::remove_if(ps.begin(), ps.end(),
                              [](const Piece& p) { return p.turn_deg == 0 && p.len_cm < 1.0f; }),
               ps.end());
      // the same run seen before (either way round)?
      Run* same = nullptr;
      bool reversed = false;
      for (auto& run : runs_) {
        if (run.loop) continue;
        if (run.a == a.sw && run.pa == a.port_out && run.b == b.sw && run.pb == b.port_in) same = &run;
        else if (run.a == b.sw && run.pa == b.port_in && run.b == a.sw && run.pb == a.port_out) {
          same = &run;
          reversed = true;
        }
        if (same) break;
      }
      if (reversed) {  // drive it the other way: pieces backwards, turns flipped
        std::reverse(ps.begin(), ps.end());
        for (auto& p : ps) p.turn_deg = -p.turn_deg;
      }
      if (!same) {
        Run run;
        run.a = a.sw;
        run.pa = a.port_out;
        run.b = b.sw;
        run.pb = b.port_in;
        run.pieces = ps;
        run.seen = 1;
        runs_.push_back(run);
        continue;
      }
      // average its straights with this observation if the curves agree
      auto curves = [](const std::vector<Piece>& v) {
        std::vector<float> t;
        for (const auto& p : v)
          if (p.turn_deg != 0) t.push_back(p.turn_deg);
        return t;
      };
      const auto ca = curves(same->pieces), cb = curves(ps);
      bool agree = ca.size() == cb.size();
      for (size_t i = 0; agree && i < ca.size(); i++) agree = std::fabs(ca[i] - cb[i]) < 12.0f;
      if (!agree) continue;
      // straights between the same curves: the k-th gap in each
      auto gaps = [](const std::vector<Piece>& v) {
        std::vector<float> g(1, 0.0f);
        for (const auto& p : v) {
          if (p.turn_deg != 0) g.push_back(0.0f);
          else g.back() += p.len_cm;
        }
        return g;
      };
      const auto gb = gaps(ps);
      std::vector<Piece> merged;
      size_t gi = 0;
      float acc = 0;
      const float w = 1.0f / (same->seen + 1);
      for (const auto& p : same->pieces) {
        if (p.turn_deg == 0) {
          acc += p.len_cm;
          continue;
        }
        const float L = acc + w * (gb[gi] - acc);
        if (L > 0.5f) merged.push_back({L, 0, 0, STRAIGHT});
        merged.push_back(p);
        acc = 0;
        ++gi;
      }
      const float L = acc + w * (gb[gi] - acc);
      if (L > 0.5f) merged.push_back({L, 0, 0, STRAIGHT});
      same->pieces = merged;
      ++same->seen;
    }
  }

  // Two switches joined points to points (a run of nothing between their
  // toes) share one toe: put both at the middle.
  for (const auto& run : runs_)
    if (!run.loop && run.pieces.empty() && run.pa == 0 && run.pb == 0 && run.a != run.b) {
      Switch& A = sw_[run.a];
      Switch& B = sw_[run.b];
      const float mx = 0.5f * (A.x + B.x), my = 0.5f * (A.y + B.y);
      A.x = B.x = mx;
      A.y = B.y = my;
    }

  // 4. Fit each run between its switch ends: change its straights as little
  //    as possible (least squares) so it ends at port b, then whole pieces,
  //    trying up/down for each to end closest.
  for (auto& run : runs_) {
    if (run.loop) continue;
    float tx, ty, th;
    port_pose(sw_[run.b], run.pb, &tx, &ty, &th);
    auto end_err = [&](float* ex, float* ey) {
      float x, y, h;
      port_pose(sw_[run.a], run.pa, &x, &y, &h);
      walk(run.pieces, &x, &y, &h);
      *ex = tx - x;
      *ey = ty - y;
    };
    std::vector<int> st;
    std::vector<float> dx, dy, meas;
    {
      float x, y, h;
      port_pose(sw_[run.a], run.pa, &x, &y, &h);
      for (int i = 0; i < int(run.pieces.size()); i++) {
        const Piece& p = run.pieces[i];
        if (p.turn_deg == 0) {
          st.push_back(i);
          dx.push_back(std::cos(h * kRad));
          dy.push_back(std::sin(h * kRad));
          meas.push_back(p.len_cm);
        }
        step(&x, &y, &h, p.len_cm, p.turn_deg, p.r_cm);
      }
    }
    float ex, ey;
    end_err(&ex, &ey);
    const int n = int(st.size());
    if (n > 0) {
      double a = 0, b = 0, c = 0;
      for (int i = 0; i < n; i++) {
        a += dx[i] * dx[i];
        b += dx[i] * dy[i];
        c += dy[i] * dy[i];
      }
      const double det = a * c - b * b;
      std::vector<float> L(n);
      for (int i = 0; i < n; i++) {
        float d;
        if (det > 1e-3) {  // minimal-norm change: delta = D^T (D D^T)^-1 e
          const double lx = (c * ex - b * ey) / det, ly = (a * ey - b * ex) / det;
          d = float(dx[i] * lx + dy[i] * ly);
        } else {  // all parallel: along their common direction
          d = (dx[i] * ex + dy[i] * ey) / n;
        }
        L[i] = std::max(0.0f, meas[i] + d);
      }
      // whole pieces
      const int nf = std::min(n, 10);
      float best = 1e18f;
      std::vector<float> keep(L);
      for (int mask = 0; mask < (1 << nf); mask++) {
        for (int i = 0; i < n; i++) {
          const float lo = std::floor(L[i] / kPiece);
          const float pcs = i < nf ? lo + ((mask >> i) & 1) : std::round(L[i] / kPiece);
          run.pieces[st[i]].len_cm = pcs * kPiece;
        }
        float fx, fy;
        end_err(&fx, &fy);
        float score = fx * fx + fy * fy;
        for (int i = 0; i < n; i++) {
          const float dv = run.pieces[st[i]].len_cm - meas[i];
          score += 0.2f * dv * dv;
        }
        if (score < best) {
          best = score;
          for (int i = 0; i < n; i++) keep[i] = run.pieces[st[i]].len_cm;
        }
      }
      for (int i = 0; i < n; i++) run.pieces[st[i]].len_cm = keep[i];
      run.pieces.erase(std::remove_if(run.pieces.begin(), run.pieces.end(),
                                      [](const Piece& p) { return p.turn_deg == 0 && p.len_cm <= 0; }),
                       run.pieces.end());
    }
    end_err(&ex, &ey);
    run.closure_cm = std::hypot(ex, ey);
  }
}

void TrackGraph::lines(const std::function<void(float, float, float, float, Kind)>& out) const {
  auto draw = [&](float x, float y, float h, const std::vector<Piece>& ps) {
    for (const auto& p : ps) {
      const int n = p.turn_deg == 0 ? 1 : std::max(2, int(std::ceil(p.len_cm / 3.0f)));
      for (int k = 0; k < n; k++) {
        const float x0 = x, y0 = y;
        step(&x, &y, &h, p.len_cm / n, p.turn_deg / n, p.r_cm);
        out(x0, y0, x, y, p.kind);
      }
    }
  };
  for (const auto& s : sw_) {
    // the switch itself: straight route and diverging S-bend
    draw(s.x, s.y, s.th, {{kSwitchLen, 0, 0, STRAIGHT}});
    draw(s.x, s.y, s.th,
         {{kOut * kRad * kR40, s.side * kOut, kR40, SWITCH},
          {kBack * kRad * kR40, -s.side * kBack, kR40, SWITCH}});
  }
  for (const auto& r : runs_) {
    if (r.loop) {
      draw(r.x0, r.y0, r.h0, r.pieces);
      continue;
    }
    float x, y, h;
    port_pose(sw_[r.a], r.pa, &x, &y, &h);
    draw(x, y, h, r.pieces);
  }
  // ends no route ever left by: a short stub
  for (int k = 0; k < int(sw_.size()); k++)
    for (int port = 0; port < 3; port++)
      if (!connected(k, port)) {
        float x, y, h;
        port_pose(sw_[k], port, &x, &y, &h);
        draw(x, y, h, {{kSwitchLen, 0, 0, STUB}});
      }
}

}  // namespace tracking
