#pragma once
#include <cstdint>
#include <vector>

#include "zones.h"

// Who may enter a crossing zone: at most one train at a time, for any number
// of trains (each on its own loop) and zones. Pure: fed every train's place
// on its loop, says for each whether it must stop at once (halt) and where it
// must stop before the next zone (gate). Driving is the caller's.
//
// A train asks for its next zone early enough to stop before it and gets it
// when nobody holds it and nobody asked earlier. It gives it back when its
// tail is clear of it. It waits clear of every zone, so a waiting train never
// keeps another one out (no deadlock; find_zones() joins zones too close
// together for that).
//
// A train whose place is not known (blind) or that somebody else drives
// (not controlled) may be anywhere on its loop: it gets every zone on it.
// A blind one halts until it has them all, then drives on to be found again.
namespace coord {

struct TrainSize {
  float nose_cm = 15, tail_cm = 15;  // from the sensor
};

struct TrainIn {
  bool sure = false;        // pos is right
  float pos = 0;            // sensor, cm on its loop
  bool controlled = true;   // we drive it: no knob, hub connected
  bool sensor = true;       // its IMU data arrive
  bool off_loop = false;    // took a wrong branch
  bool active = true;       // false: parked, not taking part (it claims nothing)
  float stop_cm = 70;       // how far before a stop it starts to slow down
};

enum class Why : uint8_t {
  FREE,         // no zone to wait for
  CROSSING,     // holds a zone
  WAITING,      // its zone is another train's
  LOST,         // blind, drives on to be found
  LOST_HOLD,    // blind, halted: a zone it might enter is another train's
  NO_SENSOR,    // halted: no data from its sensor
  NOT_OURS,     // knob or no hub
  FAULT,
  PARKED,
};

struct TrainOut {
  bool halt = false;    // brake now
  bool gate = false;    // stop before gate_d (cm ahead, < 0: overrun)
  float gate_d = 0;
  int zone = -1;        // the zone waited for / held
  Why why = Why::FREE;
};

enum class Fault : uint8_t { NONE, BOTH_LOST, OFF_LOOP, IN_ZONE, NOT_FOUND };

class Crossing {
 public:
  struct Params {
    float margin_cm = 10;    // the nose waits this far before, the tail clears by this much
    float ask_cm = 20;       // asks this much earlier than it would have to slow down
    float lost_s = 0.3f;     // unsure for longer than this: blind
    float find_s = 60.0f;    // driving blind for longer than this: given up (fault)
  };
  void set_params(const Params& p) { p_ = p; }
  const Params& params() const { return p_; }

  // The loops' lengths and zone passages (find_zones), one per train.
  void configure(const std::vector<float>& loop_len, const ZoneMap& zones,
                 const std::vector<TrainSize>& size);
  void reset();  // nobody holds anything, no fault
  const std::vector<TrainOut>& update(float dt, const std::vector<TrainIn>& in);

  const std::vector<TrainOut>& out() const { return out_; }
  int holder(int zone) const { return zone_[zone].holder; }  // -1 free
  int zones() const { return int(zone_.size()); }
  // All trains halt until reset().
  Fault fault() const { return fault_; }
  int fault_train() const { return fault_train_; }
  // The room a loop needs between two zones for find_zones().
  static float room(const TrainSize& s, const Params& p) { return s.nose_cm + s.tail_cm + 2 * p.margin_cm; }

 private:
  struct Zone {
    int holder = -1;
    bool entered = false;        // the holder has been in it since it got it
    bool claimed = false;        // held because the holder is blind / not ours
    std::vector<int> queue;      // trains asking, first come first
  };
  struct Train {
    float len = 0;
    TrainSize size;
    std::vector<ZonePass> pass;
    float unsure_s = 0;
    bool blind = true;
    float blind_s = 0;  // driven blind
    float pos = 0;
  };
  // distance from a forward to b on a loop, 0..len
  static float ahead(float a, float b, float len);
  // clear of pass q: behind its exit by tail + margin, its nose before its entry
  bool clear(const Train& t, const ZonePass& q) const;
  bool inside(const Train& t, const ZonePass& q) const;  // part of the train is in it
  // To the place to wait before q: cm ahead, < 0 when overrun by up to the margin or inside q.
  float to_wait(const Train& t, const ZonePass& q) const;
  void leave_queue(int train, int except_zone = -1);
  void raise(Fault f, int train);

  Params p_;
  std::vector<Train> train_;
  std::vector<Zone> zone_;
  std::vector<TrainOut> out_;
  Fault fault_ = Fault::NONE;
  int fault_train_ = -1;
};

}  // namespace coord
