#include "crossing.h"

#include <algorithm>
#include <cmath>

namespace coord {

void Crossing::configure(const std::vector<float>& len, const ZoneMap& zones,
                         const std::vector<TrainSize>& size) {
  train_.assign(len.size(), Train());
  for (size_t i = 0; i < len.size(); i++) {
    train_[i].len = len[i];
    train_[i].size = size[i];
    train_[i].pass = zones.pass[i];
  }
  zone_.assign(zones.zones, Zone());
  reset();
}

void Crossing::reset() {
  for (auto& z : zone_) z = Zone();
  for (auto& t : train_) t.blind = true, t.unsure_s = t.blind_s = 0;
  out_.assign(train_.size(), TrainOut());
  fault_ = Fault::NONE;
  fault_train_ = -1;
}

float Crossing::ahead(float a, float b, float len) {
  float d = std::fmod(b - a, len);
  return d < 0 ? d + len : d;
}

bool Crossing::clear(const Train& t, const ZonePass& q) const {
  // free stretch: from the tail clear of the exit to the nose at the entry
  const float from = q.out + t.size.tail_cm + p_.margin_cm, to = q.in - t.size.nose_cm;
  return ahead(from, t.pos, t.len) <= ahead(from, to, t.len);
}

bool Crossing::inside(const Train& t, const ZonePass& q) const {
  const float from = q.in - t.size.nose_cm, to = q.out + t.size.tail_cm;
  const float d = ahead(from, t.pos, t.len);
  return d > 0 && d < to - from;
}

float Crossing::to_wait(const Train& t, const ZonePass& q) const {
  const float wait = q.in - t.size.nose_cm - p_.margin_cm;
  if (inside(t, q)) return -ahead(wait, t.pos, t.len);
  // an overrun by less than the margin still counts as this pass
  return ahead(t.pos, wait + p_.margin_cm, t.len) - p_.margin_cm;
}

void Crossing::leave_queue(int train, int except) {
  for (int z = 0; z < zones(); z++)
    if (z != except) {
      auto& q = zone_[z].queue;
      q.erase(std::remove(q.begin(), q.end(), train), q.end());
    }
}

void Crossing::raise(Fault f, int train) {
  if (fault_ != Fault::NONE) return;
  fault_ = f;
  fault_train_ = train;
}

const std::vector<TrainOut>& Crossing::update(float dt, const std::vector<TrainIn>& in) {
  const int n = int(train_.size());
  auto uses = [&](int i, int z) {
    for (const auto& q : train_[i].pass)
      if (q.zone == z) return true;
    return false;
  };
  for (int i = 0; i < n; i++) {
    Train& t = train_[i];
    if (in[i].sure) t.pos = in[i].pos;
    t.unsure_s = in[i].sure ? 0 : t.unsure_s + dt;
    // a short flicker does not stop a train that was sure
    t.blind = !in[i].sensor || (!in[i].sure && (t.blind || t.unsure_s > p_.lost_s));
    if (in[i].active && in[i].off_loop) raise(Fault::OFF_LOOP, i);
  }
  // two blind trains with a zone in common: nobody can be let on
  for (int z = 0; z < zones(); z++) {
    int blind = -1;
    for (int i = 0; i < n; i++)
      if (in[i].active && in[i].controlled && train_[i].blind && uses(i, z)) {
        if (blind >= 0) raise(Fault::BOTH_LOST, i);
        blind = i;
      }
  }
  auto claims_all = [&](int i) { return in[i].active && (train_[i].blind || !in[i].controlled); };

  // give back: the tail is clear of every passage of the zone
  for (int z = 0; z < zones(); z++) {
    Zone& Z = zone_[z];
    const int h = Z.holder;
    if (h < 0) continue;
    if (!in[h].active) {
      Z.holder = -1;
      continue;
    }
    if (claims_all(h)) {
      Z.claimed = true;
      continue;
    }
    if (!in[h].sure) continue;  // a flicker: as it was
    bool clr = true, near = false;
    for (const auto& q : train_[h].pass) {
      if (q.zone != z) continue;
      clr = clr && clear(train_[h], q);
      near = near || to_wait(train_[h], q) <= in[h].stop_cm + p_.ask_cm;
    }
    if (!clr) Z.entered = true;
    else if (Z.claimed) Z.entered = !near;  // found again: kept if it could not stop before it
    Z.claimed = false;
    if (clr && Z.entered) Z.holder = -1;
  }
  // asking
  std::vector<int> next(n, -1);       // the pass a sure train comes to next
  std::vector<float> gate(n, 0.0f);   // distance to its waiting point
  std::vector<std::pair<float, std::pair<int, int>>> asks;  // new ones: distance, train, zone
  for (int i = 0; i < n; i++) {
    const Train& t = train_[i];
    if (!in[i].active) {
      leave_queue(i);
      continue;
    }
    if (claims_all(i)) {
      leave_queue(i);
      for (const auto& q : t.pass) {  // before anyone who only waits for it
        auto& Q = zone_[q.zone].queue;
        if (zone_[q.zone].holder != i && std::find(Q.begin(), Q.end(), i) == Q.end())
          Q.insert(Q.begin(), i);
      }
      continue;
    }
    float best = 1e9f;
    for (int k = 0; k < int(t.pass.size()); k++) {
      const ZonePass& q = t.pass[k];
      if (zone_[q.zone].holder == i) continue;
      const float d = to_wait(t, q);
      if (d < best) best = d, next[i] = k;
    }
    gate[i] = best;
    const int z = next[i] < 0 ? -1 : t.pass[next[i]].zone;
    const bool ask = z >= 0 && best <= in[i].stop_cm + p_.ask_cm;
    leave_queue(i, ask ? z : -1);
    if (ask) {
      auto& Q = zone_[z].queue;
      if (std::find(Q.begin(), Q.end(), i) == Q.end()) asks.push_back({best, {i, z}});
    }
  }
  std::sort(asks.begin(), asks.end());  // in the same moment: the nearer one first
  for (const auto& a : asks) zone_[a.second.second].queue.push_back(a.second.first);
  // giving
  for (int z = 0; z < zones(); z++) {
    Zone& Z = zone_[z];
    if (Z.holder >= 0 || Z.queue.empty()) continue;
    Z.holder = Z.queue.front();
    Z.queue.erase(Z.queue.begin());
    Z.entered = Z.claimed = false;
  }
  // a train in a zone it does not hold
  for (int i = 0; i < n; i++) {
    if (!in[i].active || train_[i].blind) continue;
    for (const auto& q : train_[i].pass)
      if (zone_[q.zone].holder != i && inside(train_[i], q)) raise(Fault::IN_ZONE, i);
  }

  for (int i = 0; i < n; i++) {
    const Train& t = train_[i];
    TrainOut& o = out_[i];
    o = TrainOut();
    for (const auto& q : t.pass)
      if (zone_[q.zone].holder == i) o.zone = q.zone, o.why = Why::CROSSING;
    if (!in[i].active) {
      o.why = Why::PARKED;
      continue;
    }
    if (fault_ != Fault::NONE) {
      o.halt = true;
      o.why = Why::FAULT;
      continue;
    }
    if (!in[i].controlled) {
      o.why = Why::NOT_OURS;
      continue;
    }
    if (t.blind) {
      bool all = true;
      for (const auto& q : t.pass) all = all && zone_[q.zone].holder == i;
      o.halt = !all || !in[i].sensor;
      if (o.halt) {
        train_[i].blind_s = 0;
      } else if ((train_[i].blind_s += dt) > p_.find_s) {
        raise(Fault::NOT_FOUND, i);  // everybody halts from the next update on
      }
      o.why = !in[i].sensor ? Why::NO_SENSOR : (all ? Why::LOST : Why::LOST_HOLD);
      continue;
    }
    train_[i].blind_s = 0;
    if (next[i] >= 0 && zone_[t.pass[next[i]].zone].holder != i) {
      o.gate = true;
      o.gate_d = gate[i];
      const int z = t.pass[next[i]].zone;
      const auto& Q = zone_[z].queue;
      if (o.why == Why::FREE && std::find(Q.begin(), Q.end(), i) != Q.end()) {
        o.why = Why::WAITING;
        o.zone = z;
      }
    }
  }
  return out_;
}

}  // namespace coord
