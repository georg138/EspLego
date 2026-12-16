#include "run_trains.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace coord {
using tracking::LoopPath;

namespace {
float ahead(float a, float b, float len) {
  const float d = std::fmod(b - a, len);
  return d < 0 ? d + len : d;
}
// the same track, whichever way round
bool same_track(const LoopPath& a, const LoopPath& b) {
  if (a.steps.size() != b.steps.size()) return false;
  for (const auto& s : a.steps)
    if (b.find(s.seg) < 0) return false;
  return true;
}
}  // namespace

int RunTrains::switch_conflict(const LoopPath& a, const LoopPath& b) {
  for (const auto& s : a.steps)
    for (const auto& q : b.steps)
      if (s.sw >= 0 && s.sw == q.sw && s.in % 3 == 0 && q.in % 3 == 0 && s.out != q.out) return s.sw;
  return -1;
}

const std::vector<RunCmd>& RunTrains::fail(Problem p, int train, int sw) {
  state_ = State::FAULT;
  problem_ = p;
  problem_train_ = train;
  problem_sw_ = sw;
  for (auto& c : cmd_) c = RunCmd();
  return cmd_;
}

bool RunTrains::check(const std::vector<RunIn>& in) {
  for (int i = 0; i < int(in.size()); i++) {
    if (!in[i].p->frozen() || in[i].p->gloc.loops().size() < 2) return fail(Problem::NO_MAP, i), false;
    if (!in[i].controlled) return fail(Problem::NO_HUB, i), false;
    if (!in[i].sensor) return fail(Problem::NO_SENSOR, i), false;
  }
  return true;
}

bool RunTrains::start(const std::vector<RunIn>& in, const std::vector<TrainSize>& size) {
  stop();
  size_ = size;
  cmd_.assign(in.size(), RunCmd());
  loop_.assign(in.size(), LoopPath());
  link_.assign(in.size(), Link());
  virtual_ = size.size() > in.size();
  zones_ = ZoneMap();
  if (!check(in)) return false;
  for (const auto& i : in) i.p->gloc.set_loop(nullptr);
  loops_ = in[0].p->gloc.loops();
  put_before_switch(0, in[0]);
  state_ = State::START;
  return true;
}

bool RunTrains::go(const std::vector<RunIn>& in) {
  if (state_ != State::PLACE) return false;
  const RunIn& t = in[cur_];
  if (!t.controlled) return fail(Problem::NO_HUB, cur_), false;
  if (!t.sensor) return fail(Problem::NO_SENSOR, cur_), false;
  put_before_switch(cur_, t);
  paused_ = false;
  state_ = State::START;
  return true;
}

void RunTrains::stop() {
  state_ = State::OFF;
  problem_ = Problem::NONE;
  problem_train_ = problem_sw_ = -1;
  paused_ = false;
  cur_ = 0;
  t_ = sure_for_ = still_ = 0;
  seen_.clear();
  left_ = gate_set_ = false;
  for (auto& c : cmd_) c = RunCmd();
}

// Where loop l meets switches, as if another train used them all.
std::vector<ZonePass> RunTrains::switches_of(const LoopPath& l, const TrainSize& size) const {
  LoopPath all;
  for (const auto& s : l.steps)
    if (s.sw >= 0) all.steps.push_back(s);
  if (all.steps.empty()) return {};
  all.len = 1;
  return find_zones({l, all}, Crossing::room(size, x_.params())).pass[0];
}

// The train stands before a switch, of any loop, give or take a hand's width.
void RunTrains::put_before_switch(int i, const RunIn& in) {
  std::vector<tracking::GraphLocator::Place> at;
  for (const auto& l : loops_)
    for (const auto& q : switches_of(l, size_[i]))
      for (float d : {-14.0f, -7.0f, 0.0f, 7.0f})
        at.push_back(tracking::GraphLocator::place_on(l, q.in - size_[i].nose_cm - x_.params().margin_cm + d));
  in.p->gloc.place(at);
}

// The train's data: while they stop, its way on is reckoned from its speed
// setting; when they are back, it is looked for around there.
void RunTrains::listen(float dt, int i, const RunIn& in) {
  Link& k = link_[i];
  tracking::Pipeline& p = *in.p;
  const uint32_t n = p.sample_count();
  if (n == k.samples) {
    k.gap_s += dt;
    if (k.gap_s > 0.1f) k.gap_cm += k.gap_cm == 0 ? p.speed_now() * k.gap_s : p.coast(dt);
  } else {
    if (in.sensor && k.silent) {
      k.silent = false;
      if (loop_[i].valid()) {
        if (!p.gloc.on_loop()) p.gloc.set_loop(&loop_[i]);  // the node restarted
        std::vector<tracking::GraphLocator::Place> at;
        for (float d : {-20.0f, -10.0f, 0.0f, 10.0f, 20.0f})
          at.push_back(tracking::GraphLocator::place_on(loop_[i], k.pos + k.since_cm + k.gap_cm + d));
        p.gloc.place(at);
      }
    }
    if (!k.silent) k.gap_s = k.gap_cm = 0;
    float pos = 0;
    if (p.gloc.sure() && p.gloc.loop_pos(&pos)) k.pos = pos, k.since_cm = 0;
    else if (!p.yaw.stationary()) k.since_cm += p.speed_now() * dt;
  }
  k.samples = n;
  if (!in.sensor) k.silent = true;
}

// Drives train cur_ until its loop is certain, then to the place before its
// next switch.
bool RunTrains::start_one(float dt, const RunIn& in) {
  tracking::Pipeline& p = *in.p;
  auto& g = p.gloc;
  RunCmd& c = cmd_[cur_];
  c.drive = !paused_;
  c.slow = true;
  if (!paused_) t_ += dt;
  if (!loop_[cur_].valid()) {
    const bool good = g.sure() && !p.yaw.stationary() && !p.moved_by_hand();
    sure_for_ = good ? sure_for_ + dt : (p.yaw.stationary() ? sure_for_ : 0);
    int seg = -1, dir = 1;
    if (!p.yaw.stationary()) gone_cm_ += std::max(0.0f, p.speed_now()) * dt;
    if (!g.best_seg(&seg, &dir)) return false;
    // (not sure in the switches: the two loops look alike there, hence the distance too)
    if (g.best_run() < 0) left_ = left_ || !seen_.empty();
    if (g.best_run() < 0 || sure_for_ < p_.sure_s) return false;
    for (int j = 0; j < cur_; j++)
      if (loop_[j].find(seg) >= 0) {
        bool shared = false;  // track other loops use too: says nothing
        for (const auto& l : loops_)
          shared = shared || (l.find(seg) >= 0 && !same_track(l, loop_[j]));
        if (!shared) {
          fail(Problem::SAME_LOOP, cur_);
          return false;
        }
      }
    const std::pair<int, int> here{seg, dir};
    float longest = 0;
    for (const auto& x : loops_) longest = std::max(longest, x.len);
    // another run without a switch between, or not back here after a whole loop: what it was
    // seen on before was a look-alike
    if ((!left_ && !seen_.empty() && seen_.back() != here) ||
        (left_ && gone_cm_ > 1.5f * longest && seen_.front() != here)) {
      seen_.clear();
      left_ = false;
    }
    if (seen_.empty()) gone_cm_ = 0;
    if (seen_.empty() || seen_.back() != here) seen_.push_back(here);
    const bool again = left_ && seen_.front() == here;
    if (!again) return false;
    // been round once: the one loop with everything it was seen on
    int hits = 0;
    LoopPath l;
    for (const auto& x : loops_) {
      bool all = true;
      for (const auto& s : seen_) all = all && x.find(s.first, s.second) >= 0;
      if (all) ++hits, l = x;
    }
    if (hits != 1) {  // it changed loops on the way (or two fit): once more from here
      seen_.assign(1, here);
      left_ = false;
      gone_cm_ = 0;
      return false;
    }
    if (gone_cm_ < 0.7f * l.len) return false;
    loop_[cur_] = l;
    g.set_loop(&l);
    // where to stand: clear of every switch, as if another train used them all
    before_ = switches_of(l, size_[cur_]);
    if (before_.empty()) {
      fail(Problem::NO_MAP, cur_);
      return false;
    }
    gate_set_ = false;
  }
  float pos = 0;
  if (!g.loop_pos(&pos) || !g.sure()) {
    if (g.off_loop()) fail(Problem::SWITCH, cur_);
    return false;  // (and without a gate: it drives on until it is sure again)
  }
  const auto& L = loop_[cur_];
  const float m = x_.params().margin_cm, nose = size_[cur_].nose_cm;
  float d = 1e9f;
  const bool last = cur_ + 1 == int(size_.size()) || virtual_;
  for (size_t k = 0; k < before_.size(); k++) {
    const ZonePass &q = before_[k], &o = before_[(k + before_.size() - 1) % before_.size()];
    const float between = ahead(o.out, q.in, L.len);
    const float back = last ? 0.0f : std::min(p_.park_cm, between / 2);
    d = std::min(d, ahead(pos, q.in - nose - back, L.len) - m);
  }
  if (!gate_set_ && d < in.stop_cm + x_.params().ask_cm) return false;  // too late: next time round
  gate_set_ = true;
  c.gate.on = true;
  c.gate.d = d;
  still_ = p.yaw.stationary() && d < 2 * m ? still_ + dt : 0;
  return still_ > 0.5f;
}

int RunTrains::switch_holder(int sw) const {
  if (state_ != State::RUN) return -1;
  for (int z = 0; z < int(zones_.segs.size()); z++)
    for (int seg : zones_.segs[z])
      for (const auto& l : loop_)
        for (const auto& s : l.steps)
          if (s.seg == seg && s.sw == sw) return x_.holder(z);
  return -1;
}

std::string RunTrains::text() const {
  char b[96];
  const auto name = [&](int i) { return char('A' + std::max(0, i)); };
  switch (state_) {
    case State::OFF: return "off";
    case State::START:
      snprintf(b, sizeof b, "%s: checking %c's loop%s", paused_ ? "stopped" : "start", name(cur_),
               loop_[cur_].valid() ? ", parking" : "");
      return b;
    case State::PLACE:
      snprintf(b, sizeof b, "put %c just before its switch, then GO", name(cur_));
      return b;
    case State::RUN: {
      std::string t = paused_ ? "stopped: " : "";
      const auto& o = x_.out();
      for (int i = 0; i < int(o.size()); i++) {
        if (i) t += ", ";
        t += name(i);
        if (virtual_ && i + 1 == int(o.size())) t += "*";
        switch (o[i].why) {
          case Why::FREE: t += " free"; break;
          case Why::CROSSING: t += " crossing"; break;
          case Why::WAITING:
            snprintf(b, sizeof b, " waits %dcm", int(std::lround(o[i].gate_d)));
            t += b;
            break;
          case Why::LOST: t += " lost, looking"; break;
          case Why::LOST_HOLD: t += " lost, holds"; break;
          case Why::NO_SENSOR: t += " no data"; break;
          case Why::NOT_OURS: t += " knob/off"; break;
          case Why::FAULT: t += " fault"; break;
          case Why::PARKED: t += " parked"; break;
        }
      }
      return t;
    }
    case State::FAULT: break;
  }
  const char c = name(problem_train_);
  switch (problem_) {
    case Problem::NONE: break;
    case Problem::NO_MAP: return "map not frozen, or both loops not on it";
    case Problem::NO_HUB: snprintf(b, sizeof b, "%c: hub off or on the knob", c); return b;
    case Problem::NO_SENSOR: snprintf(b, sizeof b, "%c: no sensor data", c); return b;
    case Problem::NOT_FOUND: snprintf(b, sizeof b, "%c not found: start before a switch", c); return b;
    case Problem::SAME_LOOP: snprintf(b, sizeof b, "%c on the other's loop: check switches", c); return b;
    case Problem::SWITCH:
      if (problem_sw_ >= 0) snprintf(b, sizeof b, "turn %c round (switch %d)", c, problem_sw_ + 1);
      else snprintf(b, sizeof b, "%c changed loops: check switches", c);
      return b;
    case Problem::BOTH_LOST: return "both lost: place them again";
    case Problem::OFF_LOOP: snprintf(b, sizeof b, "%c left its loop: check switches", c); return b;
    case Problem::IN_ZONE: snprintf(b, sizeof b, "%c in an occupied crossing", c); return b;
    case Problem::MAP_CHANGED: return "the map changed";
  }
  return "";
}

bool RunTrains::run_together(const std::vector<RunIn>& in) {
  if (virtual_) {  // a loop that could be driven along with the first train's
    const LoopPath* v = nullptr;
    for (const auto& l : loops_)
      if (!v && !same_track(l, loop_[0]) && switch_conflict(l, loop_[0]) < 0 &&
          find_zones({loop_[0], l}, Crossing::room(size_[0], x_.params())).zones > 0)
        v = &l;
    if (!v) return fail(Problem::NO_MAP, 0), false;
    loop_.resize(1);
    loop_.push_back(*v);
    virtual_pos_ = 0;
  }
  const int n = int(loop_.size());
  for (int i = 0; i < n; i++)
    for (int j = 0; j < i; j++) {
      const int sw = switch_conflict(loop_[j], loop_[i]);
      if (sw >= 0) return fail(Problem::SWITCH, i, sw), false;
    }
  float room = 0;
  std::vector<float> len;
  for (int i = 0; i < n; i++) {
    room = std::max(room, Crossing::room(size_[i], x_.params()));
    len.push_back(loop_[i].len);
  }
  zones_ = find_zones(loop_, room);
  if (zones_.no_room >= 0) return fail(Problem::SAME_LOOP, zones_.no_room), false;
  x_.configure(len, zones_, size_);
  if (virtual_) virtual_pos_ = zones_.pass[1][0].out + size_[1].tail_cm + x_.params().margin_cm + 1;
  (void)in;
  state_ = State::RUN;
  return true;
}

const std::vector<RunCmd>& RunTrains::update(float dt, const std::vector<RunIn>& in) {
  for (auto& c : cmd_) c = RunCmd();
  if (state_ == State::OFF || state_ == State::FAULT) return cmd_;
  const int n = int(in.size());
  for (int i = 0; i < n; i++) {
    if (!in[i].p->frozen()) return fail(Problem::MAP_CHANGED, i);
    listen(dt, i, in[i]);
    if (loop_[i].valid() && !link_[i].silent && !in[i].p->gloc.on_loop()) return fail(Problem::MAP_CHANGED, i);
  }
  if (state_ == State::PLACE) return cmd_;
  if (state_ == State::START) {
    if (!in[cur_].controlled) return fail(Problem::NO_HUB, cur_);
    if (!in[cur_].sensor) return fail(Problem::NO_SENSOR, cur_);
    const bool known = start_one(dt, in[cur_]);
    if (state_ == State::FAULT) return cmd_;
    if (t_ > p_.start_s) return fail(Problem::NOT_FOUND, cur_);
    if (!known) return cmd_;
    ++cur_;
    t_ = sure_for_ = still_ = 0;
    seen_.clear();
    left_ = gate_set_ = false;
    if (cur_ < n) {
      state_ = State::PLACE;
      return cmd_;
    }
    cur_ = n - 1;
    if (!run_together(in)) return cmd_;
  }
  std::vector<TrainIn> ti(n);
  for (int i = 0; i < n; i++) {
    const auto& p = *in[i].p;
    float pos = 0;
    ti[i].sure = p.gloc.loop_pos(&pos) && p.gloc.sure() && !p.moved_by_hand();
    ti[i].pos = pos;
    ti[i].controlled = in[i].controlled;
    ti[i].sensor = in[i].sensor && !link_[i].silent;
    ti[i].off_loop = p.gloc.off_loop();
    ti[i].stop_cm = in[i].stop_cm;
  }
  if (virtual_) {
    TrainIn v;
    v.sure = true;
    v.pos = virtual_pos_;
    ti.push_back(v);
  }
  const auto& o = x_.update(dt, ti);
  if (virtual_ && !paused_ && !o[n].halt && !(o[n].gate && o[n].gate_d < 1))
    virtual_pos_ = std::fmod(virtual_pos_ + 15.0f * dt, loop_[n].len);  // slow: in the way often
  switch (x_.fault()) {
    case Fault::NONE: break;
    case Fault::BOTH_LOST: return fail(Problem::BOTH_LOST, x_.fault_train());
    case Fault::OFF_LOOP: return fail(Problem::OFF_LOOP, x_.fault_train());
    case Fault::IN_ZONE: return fail(Problem::IN_ZONE, x_.fault_train());
    case Fault::NOT_FOUND: return fail(Problem::NOT_FOUND, x_.fault_train());
  }
  for (int i = 0; i < n; i++) {
    cmd_[i].drive = !o[i].halt && !paused_;
    cmd_[i].gate.on = o[i].gate;
    cmd_[i].gate.d = o[i].gate_d;
  }
  return cmd_;
}

}  // namespace coord
