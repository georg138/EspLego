#include "stop_program.h"

#include <algorithm>
#include <cmath>

namespace tracking {

void StopProgram::reset() {
  st_.reset();
  key_ = skip_ = -1;
  done_ = st_.done();
  have_ = false;
  d_ = 0;
}

int StopProgram::update(float dt, const StopSource& src, const StopRules& r, bool stationary,
                        int cruise, const GateStop& gate) {
  // the gate opened: on at once, also while slowing down for it
  if (key_ == kGateKey && !gate.on && st_.state() != StationStop::CRUISE) {
    st_.release();
    done_ = st_.done();
    key_ = -1;
    have_ = false;
  }
  // the stop just served counts again once the train is past it
  if (skip_ >= 0) {
    float ds = 0;
    if (!src.stop_distance(r, skip_, &ds) || std::fabs(ds) > rearm_cm) skip_ = -1;
  }
  float d = 0;
  bool have = false;
  switch (st_.state()) {
    case StationStop::CRUISE: {
      int k = -1;
      have = src.next_stop(r, skip_, &d, &k);
      if (gate.on && (!have || gate.d <= d)) {
        have = true;
        d = std::max(0.0f, gate.d);  // overrun: stand, never on through it
        k = kGateKey;
      }
      if (have) key_ = k;
      break;
    }
    case StationStop::APPROACH:
      if (key_ == kGateKey) {
        have = true;
        d = std::max(0.0f, gate.d);
        break;
      }
      if (gate.on && src.stop_distance(r, key_, &d) && gate.d < d) {
        key_ = kGateKey;  // the gate closed before the stop it was heading for
        have = true;
        d = std::max(0.0f, gate.d);
        break;
      }
      have = key_ >= 0 && src.stop_distance(r, key_, &d);
      break;
    case StationStop::STOPPING:
      if (key_ == kGateKey) {
        have = true;
        d = gate.d;
        break;
      }
      have = key_ >= 0 && src.stop_distance(r, key_, &d);
      break;
    case StationStop::WAIT:
      break;
  }
  have_ = have || st_.state() == StationStop::WAIT;
  if (have) d_ = d;
  st_.set_wait(key_ == kGateKey ? 1e9f : key_ == kStationKey ? r.wait_station_s : r.wait_switch_s);
  const int t = st_.update(dt, have, d, stationary, cruise, src.speed_cms());
  if (st_.done() != done_) {  // waited (or gave up): skip it until past
    done_ = st_.done();
    skip_ = key_;
    have_ = false;
  }
  return t;
}

}  // namespace tracking
