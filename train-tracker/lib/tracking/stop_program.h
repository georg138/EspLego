#pragma once
#include <cstdint>

#include "station_stop.h"

namespace tracking {

// Which stops AUTO makes: the station, and/or before switches, split (facing:
// entered at the points end) and/or trail (entered at an exit).
struct StopRules {
  bool station = false, split = false, trail = false;
  float gap_cm = 10.0f;  // a switch stop is this far before the switch end
  float wait_station_s = 10.0f, wait_switch_s = 5.0f;
};

// Where the stops are, seen from the train (Pipeline implements it). Keys:
// kStationKey, or a switch end's node (switch * 3 + port, port 0 = points).
constexpr int kStationKey = 1000;
constexpr int kGateKey = 1001;

// A stop without a waiting time, from outside (coord::Crossing: the place to
// wait before a crossing): stands there for as long as it is on.
struct GateStop {
  bool on = false;
  float d = 0;  // cm ahead; < 0: overrun
};

class StopSource {
 public:
  virtual ~StopSource() = default;
  // The nearest enabled stop ahead (d >= 0), not skip_key.
  virtual bool next_stop(const StopRules& r, int skip_key, float* d, int* key) const = 0;
  // The signed distance to that stop (- just passed), if it is still there.
  virtual bool stop_distance(const StopRules& r, int key, float* d) const = 0;
  // The train's speed (cm/s), 0 = not known.
  virtual float speed_cms() const { return 0; }
};

// AUTO with stops: picks the next stop, drives the StationStop towards it
// (held while approaching), and after a stop skips it until the train is
// past it (more than rearm_cm away, or gone), so it neither stops twice nor
// misses the next stop just behind it.
class StopProgram {
 public:
  float rearm_cm = 40.0f;

  void reset();
  int update(float dt, const StopSource& src, const StopRules& r, bool stationary, int cruise,
             const GateStop& gate = GateStop());

  const StationStop& stop() const { return st_; }
  StationStop& stop() { return st_; }
  // The stop it is heading for (-1 none) and the distance last seen.
  int key() const { return have_ ? key_ : -1; }
  float distance() const { return d_; }

 private:
  StationStop st_;
  int key_ = -1, skip_ = -1, done_ = 0;
  bool have_ = false;
  float d_ = 0;
};

}  // namespace tracking
