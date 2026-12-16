#include "graph_locator.h"

#include <algorithm>
#include <cmath>
#include <functional>

namespace tracking {
namespace {
constexpr float kRad = 3.14159265f / 180.0f;
constexpr float kSwitchLen = 25.6f, kR40 = 32.0f;
constexpr float kOut = 36.8699f, kBack = kOut - 22.5f;

float wrap180(float a) {
  a = std::fmod(a, 360.0f);
  if (a > 180) a -= 360;
  if (a <= -180) a += 360;
  return a;
}
}  // namespace

void GraphLocator::reset() {
  seg_.clear();
  hyp_.clear();
  sure_ = false;
  have_last_ = false;
  need_seed_ = false;
  lost_ = lost_offset_ok_ = false;
  loop_ = LoopPath();
  off_loop_ = false;
  off_for_ = 0;
  place_.clear();
  placed_ = false;
}

GraphLocator::Place GraphLocator::place_on(const LoopPath& l, float cm) {
  cm = std::fmod(cm, l.len);
  if (cm < 0) cm += l.len;
  size_t i = 0;
  while (i + 1 < l.steps.size() && l.steps[i + 1].at <= cm) ++i;
  const auto& st = l.steps[i];
  const float d = std::min(cm - st.at, st.len);
  return {st.seg, st.dir, st.dir > 0 ? d : st.len - d};
}

void GraphLocator::place(const std::vector<Place>& at) {
  place_ = at;
  placed_ = true;
  sure_ = false;
  lost_ = false;
  lost_for_ = unsure_for_ = 0;
}

std::vector<LoopPath> GraphLocator::loops(size_t max) const {
  std::vector<LoopPath> out;
  std::vector<std::pair<int, int>> way;
  std::function<void()> go = [&] {  // extends `way` by every segment it can go on to
    const auto [seg, dir] = way.back();
    std::vector<std::pair<int, int>> nx;
    const int end = dir > 0 ? seg_[seg].n1 : seg_[seg].n0;
    if (end < 0) return;
    next(seg, end, &nx);
    for (const auto& o : nx) {
      if (out.size() >= max) return;
      if (o == way.front()) {
        LoopPath l;
        for (const auto& w : way) {
          const Seg& g = seg_[w.first];
          LoopPath::Step st;
          st.seg = w.first;
          st.dir = w.second;
          st.run = g.run;
          st.sw = g.sw;
          st.at = l.len;
          st.len = g.len;
          st.in = w.second > 0 ? g.n0 : g.n1;
          st.out = w.second > 0 ? g.n1 : g.n0;
          l.steps.push_back(st);
          l.len += g.len;
        }
        out.push_back(l);
        continue;
      }
      // each loop is found from its lowest segment; no segment twice
      bool used = o.first <= way.front().first;
      for (const auto& w : way) used = used || w.first == o.first;
      if (used) continue;
      way.push_back(o);
      go();
      way.pop_back();
    }
  };
  for (int i = 0; i < int(seg_.size()); i++)
    for (int dir : {1, -1}) {
      if (out.size() >= max) return out;
      if (seg_[i].loop) {
        LoopPath l;
        LoopPath::Step st;
        st.seg = i;
        st.dir = dir;
        st.run = seg_[i].run;
        st.len = l.len = seg_[i].len;
        l.steps.push_back(st);
        out.push_back(l);
        continue;
      }
      way.assign(1, {i, dir});
      go();
    }
  return out;
}

void GraphLocator::set_loop(const LoopPath* loop) {
  loop_ = loop ? *loop : LoopPath();
  off_loop_ = false;
  off_for_ = 0;
  placed_ = false;
  place_.clear();
  std::vector<Hyp> keep;
  for (Hyp h : hyp_) {
    h.off = false;
    if (allowed(h.seg, h.dir)) keep.push_back(h);
  }
  hyp_.swap(keep);
  if (hyp_.empty()) {
    sure_ = false;
    need_seed_ = !seg_.empty();
    seed_near_ = have_last_;
  }
}

bool GraphLocator::loop_pos(float* cm) const {
  if (!loop_.valid() || hyp_.empty() || hyp_[0].off) return false;
  const int i = loop_.find(hyp_[0].seg, hyp_[0].dir);
  if (i < 0) return false;
  const auto& st = loop_.steps[i];
  *cm = st.at + (st.dir > 0 ? hyp_[0].s : st.len - hyp_[0].s);
  return true;
}

bool GraphLocator::best_seg(int* seg, int* dir) const {
  if (hyp_.empty()) return false;
  *seg = hyp_[0].seg;
  *dir = hyp_[0].dir;
  return true;
}

void GraphLocator::set_graph(const TrackGraph& g) {
  // where the hypotheses are now, to carry them over to the new graph
  struct Old {
    float x, y, h;  // travel heading
    Hyp hyp;
  };
  loop_ = LoopPath();
  off_loop_ = false;
  off_for_ = 0;
  std::vector<Old> old;
  for (const Hyp& h : hyp_) {
    if (h.off) continue;
    float x, y, hd, k;
    pose(seg_[h.seg], h.s, &x, &y, &hd, &k);
    old.push_back({x, y, hd + (h.dir < 0 ? 180 : 0), h});
  }
  seg_.clear();
  // sample a piece list from a pose every <= 1 cm
  auto make = [&](float x, float y, float h, const std::vector<TrackGraph::Piece>& ps) {
    Seg s;
    float pos = 0;
    s.x.push_back(x);
    s.y.push_back(y);
    s.h.push_back(h);
    s.k.push_back(ps.empty() ? 0.0f : (ps[0].len_cm > 0 ? ps[0].turn_deg / ps[0].len_cm : 0.0f));
    s.len = 0;
    std::vector<float> sv(1, 0.0f);
    for (const auto& p : ps) {
      const int n = std::max(1, int(std::ceil(p.len_cm)));
      const float dl = p.len_cm / n, dt = p.turn_deg / n;
      const float k = p.len_cm > 0 ? p.turn_deg / p.len_cm : 0;
      for (int i = 0; i < n; i++) {
        if (dt == 0) {
          x += std::cos(h * kRad) * dl;
          y += std::sin(h * kRad) * dl;
        } else {
          const float sg = dt > 0 ? 1.0f : -1.0f, r = std::fabs(dl / (dt * kRad));
          const float a0 = h * kRad, a1 = (h + dt) * kRad;
          x += sg * r * (std::sin(a1) - std::sin(a0));
          y -= sg * r * (std::cos(a1) - std::cos(a0));
          h += dt;
        }
        pos += dl;
        s.x.push_back(x);
        s.y.push_back(y);
        s.h.push_back(h);
        s.k.push_back(k);
        sv.push_back(pos);
      }
    }
    s.len = pos;
    // resample to whole cm so lookups are direct
    Seg u = s;
    if (pos > 0) {
      const int n = int(std::ceil(pos)) + 1;
      u.x.assign(n, 0);
      u.y.assign(n, 0);
      u.h.assign(n, 0);
      u.k.assign(n, 0);
      size_t j = 0;
      for (int i = 0; i < n; i++) {
        const float q = std::min(float(i), pos);
        while (j + 1 < sv.size() - 1 && sv[j + 1] < q) ++j;
        const float span = sv[j + 1] - sv[j];
        const float f = span > 0 ? (q - sv[j]) / span : 0;
        u.x[i] = s.x[j] + f * (s.x[j + 1] - s.x[j]);
        u.y[i] = s.y[j] + f * (s.y[j + 1] - s.y[j]);
        u.h[i] = s.h[j] + f * (s.h[j + 1] - s.h[j]);
        u.k[i] = s.k[j + 1];
      }
    }
    return u;
  };
  const auto& SW = g.switches();
  for (int r = 0; r < int(g.runs().size()); r++) {
    const auto& run = g.runs()[r];
    float x = run.x0, y = run.y0, h = run.h0;
    if (!run.loop) TrackGraph::port_pose(SW[run.a], run.pa, &x, &y, &h);
    Seg s = make(x, y, h, run.pieces);
    s.run = r;
    s.loop = run.loop;
    if (!run.loop) {
      s.n0 = run.a * 3 + run.pa;
      s.n1 = run.b * 3 + run.pb;
    }
    seg_.push_back(s);
  }
  for (int k = 0; k < int(SW.size()); k++) {
    const auto& w = SW[k];
    Seg st = make(w.x, w.y, w.th, {{kSwitchLen, 0, 0, TrackGraph::STRAIGHT}});
    st.sw = k;
    st.n0 = k * 3;
    st.n1 = k * 3 + 1;
    seg_.push_back(st);
    Seg dv = make(w.x, w.y, w.th,
                  {{kOut * kRad * kR40, w.side * kOut, kR40, TrackGraph::SWITCH},
                   {kBack * kRad * kR40, -w.side * kBack, kR40, TrackGraph::SWITCH}});
    dv.sw = k;
    dv.n0 = k * 3;
    dv.n1 = k * 3 + 2;
    seg_.push_back(dv);
  }
  // Each hypothesis onto the nearest point of the new graph going its way
  // (the graph is rebuilt after every lap, mostly unchanged): keeps what it
  // learned (cost, offset, age).
  hyp_.clear();
  for (const Old& o : old) {
    float best = 15.0f;
    Hyp nh = o.hyp;
    bool found = false;
    for (int i = 0; i < int(seg_.size()); i++) {
      const Seg& g = seg_[i];
      for (int j = 0; j < int(g.x.size()); j++) {
        const float d = std::hypot(g.x[j] - o.x, g.y[j] - o.y);
        if (d >= best) continue;
        for (int dir : {1, -1}) {
          const float dh = wrap180(g.h[j] + (dir < 0 ? 180 : 0) - o.h);
          if (std::fabs(dh) > 30) continue;
          best = d;
          nh.seg = i;
          nh.dir = dir;
          nh.s = std::min(float(j), g.len);
          nh.offset = o.hyp.offset - dh;
          found = true;
        }
      }
    }
    if (found) hyp_.push_back(nh);
  }
  prune();
  need_seed_ = hyp_.empty() && !seg_.empty();
  seed_near_ = have_last_;
}

void GraphLocator::pose(const Seg& g, float s, float* x, float* y, float* h, float* k) const {
  const int n = int(g.x.size());
  if (n == 1 || g.len <= 0) {
    *x = g.x[0];
    *y = g.y[0];
    *h = g.h[0];
    *k = 0;
    return;
  }
  s = std::max(0.0f, std::min(g.len, s));
  const int i = std::min(n - 2, int(s));
  const float f = s - i;
  *x = g.x[i] + f * (g.x[i + 1] - g.x[i]);
  *y = g.y[i] + f * (g.y[i + 1] - g.y[i]);
  *h = g.h[i] + f * (g.h[i + 1] - g.h[i]);
  *k = g.k[i + 1];
}

void GraphLocator::next(int from, int node, std::vector<std::pair<int, int>>* out) const {
  out->clear();
  const int sw = node / 3, port = node % 3;
  if (seg_[from].sw < 0) {
    // from a run into the switch at `port`: from its points end on into either
    // route, from an exit back through its route
    for (int i = 0; i < int(seg_.size()); i++) {
      const Seg& g = seg_[i];
      if (g.sw != sw) continue;
      if (port == 0) out->push_back({i, +1});
      else if (g.n1 == node) out->push_back({i, -1});
    }
    return;
  }
  // out of a switch at `port`: onto the run attached there
  for (int i = 0; i < int(seg_.size()); i++) {
    const Seg& g = seg_[i];
    if (g.sw >= 0 || g.loop || i == from) continue;
    if (g.n0 == node) out->push_back({i, +1});
    else if (g.n1 == node) out->push_back({i, -1});
  }
}

void GraphLocator::seed(float heading, bool near_last, bool keep) {
  if (!keep) hyp_.clear();
  const size_t had = hyp_.size();
  for (int pass = 0; pass < 2 && hyp_.size() == had; pass++) {
    const bool near = near_last && pass == 0;
    for (int i = 0; i < int(seg_.size()); i++) {
      const Seg& g = seg_[i];
      const int n = std::max(1, int(g.len / p_.seed_step_cm));
      for (int j = 0; j <= n; j++) {
        const float s = g.len * j / n;
        float x, y, h, k;
        pose(g, s, &x, &y, &h, &k);
        for (int dir : {1, -1}) {
          if (!allowed(i, dir)) continue;
          const float ht = h + (dir < 0 ? 180 : 0);
          if (near && (std::hypot(x - last_x_, y - last_y_) > 50 ||
                       std::fabs(wrap180(ht - last_h_)) > 40))
            continue;
          Hyp hp;
          hp.seg = i;
          hp.dir = dir;
          hp.s = s;
          hp.offset = wrap180(heading - ht);
          hp.speed = p_.default_speed;
          hyp_.push_back(hp);
        }
      }
    }
  }
}

void GraphLocator::lose() {
  if (!lost_) lost_offset_ok_ = sure_;
  lost_ = true;
  sure_ = false;
  off_loop_ = false;
  off_for_ = 0;
}

void GraphLocator::update(float dt, float heading, float speed, bool moving) {
  heading_ = heading;
  if (seg_.empty()) return;
  if (!place_.empty()) {
    hyp_.clear();
    for (const Place& w : place_) {
      if (w.seg < 0 || w.seg >= int(seg_.size()) || !allowed(w.seg, w.dir)) continue;
      float x, y, h, k;
      pose(seg_[w.seg], w.s, &x, &y, &h, &k);
      Hyp hp;
      hp.seg = w.seg;
      hp.dir = w.dir;
      hp.s = w.s;
      hp.offset = wrap180(heading - (h + (w.dir < 0 ? 180 : 0)));
      hp.speed = p_.default_speed;
      hyp_.push_back(hp);
    }
    place_.clear();
    need_seed_ = false;
  }
  if (hyp_.empty() && placed_ && !loop_.valid()) return;  // not where it was said to be
  if (need_seed_ || hyp_.empty()) {
    seed(heading, need_seed_ && seed_near_);
    need_seed_ = false;
  }
  if (!moving || dt <= 0) return;
  if (lost_) {
    lost_ = false;
    const bool facing = lost_offset_ok_ && !hyp_.empty();
    const float off = facing ? hyp_[0].offset : 0.0f;
    seed(heading, false);
    if (facing) {
      std::vector<Hyp> f;
      for (const Hyp& h : hyp_)
        if (std::fabs(wrap180(h.offset - off)) < 40.0f) f.push_back(h);
      if (!f.empty()) hyp_.swap(f);
    }
    lost_for_ = unsure_for_ = 0;
  }

  std::vector<Hyp> out;
  std::vector<std::pair<int, int>> nx;
  for (const Hyp& h0 : hyp_) {
    Hyp h = h0;
    float x, y, hm, k;
    pose(seg_[h.seg], h.s, &x, &y, &hm, &k);
    h.speed = speed > 0 ? speed : p_.default_speed;
    const float v = std::fabs(k) > p_.curve_deg_cm ? h.speed : h.speed * p_.straight_factor;
    // advance, splitting at switches
    std::vector<Hyp> work(1, h);
    float left = v * dt;
    for (int guard = 0; guard < 6 && !work.empty(); guard++) {
      std::vector<Hyp> again;
      for (Hyp w : work) {
        const Seg& g = seg_[w.seg];
        const float ns = w.s + w.dir * left;
        if (g.loop) {
          w.s = std::fmod(ns + g.len, g.len);
          out.push_back(w);
          continue;
        }
        if (ns >= 0 && ns <= g.len) {
          w.s = ns;
          out.push_back(w);
          continue;
        }
        const float over = w.dir > 0 ? ns - g.len : -ns;
        next(w.seg, w.dir > 0 ? g.n1 : g.n0, &nx);
        for (const auto& o : nx) {
          const int si = o.first, d = o.second;
          Hyp c = w;
          c.seg = si;
          c.dir = d;
          c.s = d > 0 ? 0 : seg_[si].len;
          c.off = w.off || !allowed(si, d);
          again.push_back(c);
        }
        left = over;  // all continue by the same remaining distance
      }
      work.swap(again);
    }
    (void)x;
    (void)y;
  }
  // compare headings
  for (Hyp& h : out) {
    const Seg& g = seg_[h.seg];
    float x, y, hm, k;
    pose(g, h.s, &x, &y, &hm, &k);
    const float ht = hm + (h.dir < 0 ? 180 : 0);
    const float e = wrap180(heading - (ht + h.offset));
    if (std::fabs(k) > p_.curve_deg_cm) {
      const float lim = p_.max_slide_cms * dt;
      float ds = p_.pos_gain * dt * e / k;
      ds = std::max(-lim, std::min(lim, ds));
      h.s = g.loop ? std::fmod(h.s + ds + g.len, g.len) : std::max(0.0f, std::min(g.len, h.s + ds));
    } else {
      h.offset += ((loop_.valid() ? p_.loop_offset_gain : p_.offset_gain) + p_.young_gain * std::exp(-h.age / p_.young_s)) * dt * e;
    }
    h.cost = h.cost * (1 - dt / p_.tau_s) + e * e * dt;
    h.age += dt;
  }
  hyp_.swap(out);
  prune();

  // the best, and whether it stands out
  sure_ = false;
  if (!hyp_.empty() && hyp_[0].off) hyp_.clear();  // nothing left on the loop: seeded again
  if (hyp_.empty()) return;
  const Hyp b = hyp_[0];  // prune() sorts by cost, the loop's first
  float bx, by, bh;
  best(&bx, &by, &bh);
  last_x_ = bx;
  last_y_ = by;
  last_h_ = bh;
  have_last_ = true;
  const float rms = std::sqrt(b.cost / p_.tau_s);
  // a branch off the loop: does it fit clearly better, and well?
  if (loop_.valid()) {
    float off = -1;
    for (const Hyp& h : hyp_)
      if (h.off && (off < 0 || h.cost < off)) off = h.cost;
    const bool gone = off >= 0 && off * p_.sure_ratio * p_.sure_ratio < b.cost &&
                      rms > p_.sure_err_deg && std::sqrt(off / p_.tau_s) < p_.sure_err_deg;
    off_for_ = gone ? off_for_ + dt : 0;
    if (off_for_ > p_.off_s) off_loop_ = true;
  }
  // all far off for a while: the train is elsewhere, look everywhere again
  lost_for_ = rms > p_.lost_err_deg && b.age > p_.lost_s ? lost_for_ + dt : 0;
  const bool look = !placed_ || loop_.valid();
  if (lost_for_ > p_.lost_s && look) {  // fresh ones everywhere, the old ones kept
    lost_for_ = 0;
    seed(heading, false, true);
    return;
  }
  refine_in_ -= dt;
  if (loop_.valid() && rms > p_.refine_err_deg && refine_in_ <= 0) {
    refine_in_ = p_.refine_s;
    const Hyp h0 = b;
    for (float o : {-1.0f, -0.5f, 0.5f, 1.0f}) {
      Hyp h = h0;  // keeps the cost so far: it only wins by fitting better from here on
      h.offset += o * p_.refine_deg;
      hyp_.push_back(h);
    }
  }
  bool alone = true;
  float rival = p_.sure_ratio * p_.sure_ratio * b.cost + 0.1f;  // the cost to beat
  if (loop_.valid() || placed_)
    rival = std::max(rival, (rms + p_.apart_deg) * (rms + p_.apart_deg) * p_.tau_s);
  for (size_t i = 1; i < hyp_.size() && alone; i++) {
    if (hyp_[i].off || hyp_[i].cost > rival) break;
    float x, y, h, k;
    pose(seg_[hyp_[i].seg], hyp_[i].s, &x, &y, &h, &k);
    if (std::hypot(x - bx, y - by) > p_.apart_cm) alone = false;
  }
  sure_ = b.age > 2.0f && rms < p_.sure_err_deg && alone && !off_loop_;
  if (sure_ && loop_.valid()) {
    // Found: it cannot jump. What fits elsewhere on the loop (an oval's other half, sooner or
    // later) is dropped; a train really lost is looked for everywhere again (below).
    std::vector<Hyp> keep;
    for (const Hyp& h : hyp_) {
      float x, y, hd, k;
      pose(seg_[h.seg], h.s, &x, &y, &hd, &k);
      if (h.off || std::hypot(x - bx, y - by) <= p_.apart_cm) keep.push_back(h);
    }
    hyp_.swap(keep);
  }
  unsure_for_ = !sure_ && rms > p_.sure_err_deg ? unsure_for_ + dt : 0;
  if (unsure_for_ > p_.unsure_s && look) {
    unsure_for_ = 0;
    seed(heading, false, true);
  }
}

void GraphLocator::prune() {
  std::sort(hyp_.begin(), hyp_.end(), [](const Hyp& a, const Hyp& b) {
    return a.off != b.off ? b.off : a.cost < b.cost;
  });
  // the same place twice: keep the better one
  std::vector<Hyp> keep;
  for (const Hyp& h : hyp_) {
    bool dup = false;
    for (const Hyp& k : keep)
      if (k.off == h.off && k.seg == h.seg && k.dir == h.dir && std::fabs(k.s - h.s) < 4.0f &&
          ((!loop_.valid() && !placed_) || std::fabs(wrap180(k.offset - h.offset)) < 3.0f)) {
        dup = true;
        break;
      }
    if (!dup) keep.push_back(h);
  }
  // young ones (just seeded) still get a chance; of the rest the best few
  std::vector<Hyp> out;
  int old = 0, off = 0;
  for (const Hyp& h : keep) {
    if (h.off) {
      if (off++ < 8) out.push_back(h);
    } else if (h.age < 1.5f) {
      if (out.size() < 200) out.push_back(h);
    } else if (old < p_.max_hyp) {
      out.push_back(h);
      ++old;
    }
  }
  hyp_.swap(out);
}

bool GraphLocator::best(float* x, float* y, float* hdg) const {
  if (hyp_.empty()) return false;
  const Hyp& b = hyp_[0];
  float k;
  pose(seg_[b.seg], b.s, x, y, hdg, &k);
  if (b.dir < 0) *hdg += 180;
  return true;
}

bool GraphLocator::near_track(float x, float y, float hdg, float max_cm, float max_deg) const {
  const float r2 = max_cm * max_cm;
  for (const Seg& g : seg_)
    for (size_t i = 0; i < g.x.size(); i++) {
      const float dx = g.x[i] - x, dy = g.y[i] - y;
      if (dx * dx + dy * dy > r2) continue;
      const float e = std::fabs(wrap180(g.h[i] - hdg));
      if (e < max_deg || e > 180 - max_deg) return true;
    }
  return false;
}

bool GraphLocator::nearest(float x, float y, float hdg, float max_cm, float max_deg, float* px,
                           float* py, float* ph, float* pk) const {
  float best = max_cm * max_cm;
  bool hit = false;
  for (const Seg& g : seg_)
    for (size_t i = 0; i < g.x.size(); i++) {
      const float dx = g.x[i] - x, dy = g.y[i] - y, d2 = dx * dx + dy * dy;
      if (d2 >= best) continue;
      const float e = std::fabs(wrap180(g.h[i] - hdg));
      const bool fwd = e < max_deg, back = e > 180 - max_deg;
      if (!fwd && !back) continue;
      best = d2;
      hit = true;
      *px = g.x[i];
      *py = g.y[i];
      *ph = fwd ? g.h[i] : wrap180(g.h[i] + 180);
      *pk = fwd ? g.k[i] : -g.k[i];
    }
  return hit;
}

bool GraphLocator::distance_to(float x, float y, int sign, float max_cm, float* d,
                               float snap_cm) const {
  if (hyp_.empty()) return false;
  // the target on each segment that passes near it
  std::vector<float> at(seg_.size(), -1.0f);
  bool any = false;
  for (size_t i = 0; i < seg_.size(); i++) {
    const Seg& g = seg_[i];
    float best = snap_cm * snap_cm;
    for (size_t j = 0; j < g.x.size(); j++) {
      const float dx = g.x[j] - x, dy = g.y[j] - y, d2 = dx * dx + dy * dy;
      if (d2 < best) {
        best = d2;
        at[i] = std::min(float(j), g.len);
        any = true;
      }
    }
  }
  if (!any) return false;
  const Hyp& h = hyp_[0];
  float found = max_cm;
  bool hit = false;
  std::vector<std::pair<int, int>> nx;
  // depth-first over the branches, by distance
  struct W {
    int seg, dir;
    float s, acc;
    int depth;
  };
  std::vector<W> stack{{h.seg, h.dir * sign, h.s, 0.0f, 0}};
  while (!stack.empty()) {
    const W w = stack.back();
    stack.pop_back();
    const Seg& g = seg_[w.seg];
    if (at[w.seg] >= 0) {
      float delta = (at[w.seg] - w.s) * w.dir;
      if (g.loop && delta < 0) delta += g.len;
      if (delta >= 0 && w.acc + delta < found) {
        found = w.acc + delta;
        hit = true;
      }
    }
    if (g.loop || w.depth >= 16) continue;
    const float acc = w.acc + (w.dir > 0 ? g.len - w.s : w.s);
    if (acc >= found) continue;
    next(w.seg, w.dir > 0 ? g.n1 : g.n0, &nx);
    for (const auto& o : nx)
      if (allowed(o.first, o.second * sign)) stack.push_back({o.first, o.second, o.second > 0 ? 0.0f : seg_[o.first].len, acc, w.depth + 1});
  }
  if (hit) *d = found;
  return hit;
}

bool GraphLocator::distance_to_switch(float max_cm, bool split, bool trail, float min_cm,
                                      int skip_node, int only_node, float* d, int* node) const {
  if (hyp_.empty() || (!split && !trail)) return false;
  const Hyp& h = hyp_[0];
  float found = max_cm;
  int hit = -1;
  std::vector<std::pair<int, int>> nx;
  struct W {
    int seg, dir;
    float s, acc;
    int depth;
  };
  std::vector<W> stack{{h.seg, h.dir, h.s, 0.0f, 0}};
  while (!stack.empty()) {
    const W w = stack.back();
    stack.pop_back();
    const Seg& g = seg_[w.seg];
    if (g.loop || w.depth >= 16) continue;
    const float acc = w.acc + (w.dir > 0 ? g.len - w.s : w.s);
    if (acc >= found) continue;
    const int end = w.dir > 0 ? g.n1 : g.n0;
    if (end < 0) continue;
    if (g.sw < 0) {  // a run's end: into a switch
      const bool facing = end % 3 == 0;
      if ((facing ? split : trail) && end != skip_node && (only_node < 0 || end == only_node) &&
          acc >= min_cm) {
        found = acc;
        hit = end;
        continue;  // anything beyond is farther
      }
    }
    next(w.seg, end, &nx);
    for (const auto& o : nx)
      if (allowed(o.first, o.second)) stack.push_back({o.first, o.second, o.second > 0 ? 0.0f : seg_[o.first].len, acc, w.depth + 1});
  }
  if (hit < 0) return false;
  *d = found;
  *node = hit;
  return true;
}

float GraphLocator::best_curvature() const {
  if (hyp_.empty()) return 0;
  float x, y, h, k;
  pose(seg_[hyp_[0].seg], hyp_[0].s, &x, &y, &h, &k);
  return std::fabs(k);
}

int GraphLocator::best_run() const {
  if (hyp_.empty()) return -1;
  return seg_[hyp_[0].seg].run;
}

}  // namespace tracking
