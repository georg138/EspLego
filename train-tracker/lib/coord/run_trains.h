#pragma once
#include <string>
#include <vector>

#include "crossing.h"
#include "pipeline.h"

// Several trains at once, each on its own loop of one fixed map, taking turns
// at the crossings. Pure: reads each train's Pipeline (and keeps its locator
// to its loop), says what each may do; the caller drives them (StopProgram
// with the gate given here).
//
// Every train is put just before the switch it will enter (its nose about
// Crossing's margin away), facing it: an oval's two halves look the same to a
// gyro, so where it starts must be known. start(): the first train drives
// alone (slowly) until its loop, direction and switches are certain: it has
// been seen on the same track twice with a crossing between. It then parks far
// before its next switch: a switch set wrong would lead the next train right
// to where it would otherwise wait. Then PLACE: the next train is put before
// its switch, and go() lets it do the same. (Put there earlier it could be hit
// by the first one.) When all are known they run together under Crossing's
// rule.
namespace coord {

struct RunIn {
  tracking::Pipeline* p = nullptr;
  bool controlled = false;  // its hub is connected and the knob has not taken it
  bool sensor = false;      // its IMU data arrive
  float stop_cm = 70;       // StationStop: ramp + coasting
};

struct RunCmd {
  bool drive = false;         // may drive (at its cruise speed); else brake
  bool slow = false;          // no faster than a careful speed
  tracking::GateStop gate;    // ... but stop there
};

class RunTrains {
 public:
  enum class State : uint8_t { OFF, START, PLACE, RUN, FAULT };
  enum class Problem : uint8_t {
    NONE,
    NO_MAP,       // not frozen, or fewer loops than trains
    NO_HUB,       // a train's hub is not ours to drive
    NO_SENSOR,
    NOT_FOUND,    // train: its place could not be found
    SAME_LOOP,    // train: on another one's loop
    SWITCH,       // sw: two trains meet it at its points but need it set differently
    BOTH_LOST, OFF_LOOP, IN_ZONE,  // while running (Crossing)
    MAP_CHANGED,
  };
  struct Params {
    float sure_s = 1.0f;       // a place counts once it was sure this long, moving
    float park_cm = 200.0f;    // a checked train parks this far before the waiting place (or
                               // half the way to it)
    float start_s = 150.0f;     // one train's start takes longer: NOT_FOUND
  };

  void set_params(const Params& p) { p_ = p; }
  // False (problem() says why) when it cannot start.
  // One size more than trains: the last one is a virtual train, driving an imagined round on a
  // loop that goes with the first one's (to try the waiting with a single train).
  bool start(const std::vector<RunIn>& in, const std::vector<TrainSize>& size);
  bool has_virtual() const { return virtual_; }
  bool go(const std::vector<RunIn>& in);  // PLACE: train starting() stands before its switch
  void stop();                    // off: the trains are the caller's again
  void pause(bool on) { paused_ = on; }  // all stand, keeping what they hold
  bool paused() const { return paused_; }
  const std::vector<RunCmd>& update(float dt, const std::vector<RunIn>& in);

  State state() const { return state_; }
  bool active() const { return state_ != State::OFF; }
  int starting() const { return cur_; }  // START, PLACE: which train
  Problem problem() const { return problem_; }
  int problem_train() const { return problem_train_; }
  int problem_switch() const { return problem_sw_; }
  const Crossing& crossing() const { return x_; }
  Crossing& crossing() { return x_; }
  const ZoneMap& zones() const { return zones_; }
  // Who holds the zone switch sw is in (-1: nobody, or in none).
  int switch_holder(int sw) const;
  // What is going on, one line ("A crossing, B waits 12cm"), and what to do after a problem.
  std::string text() const;
  // A switch both loops reach at its points but leave by different exits, or -1.
  static int switch_conflict(const tracking::LoopPath& a, const tracking::LoopPath& b);

 private:
  const std::vector<RunCmd>& fail(Problem p, int train, int sw = -1);
  bool start_one(float dt, const RunIn& in);  // true: known and standing
  bool check(const std::vector<RunIn>& in);
  bool run_together(const std::vector<RunIn>& in);

  Params p_;
  State state_ = State::OFF;
  Problem problem_ = Problem::NONE;
  int problem_train_ = -1, problem_sw_ = -1;
  bool paused_ = false;
  std::vector<TrainSize> size_;
  std::vector<RunCmd> cmd_;
  std::vector<tracking::LoopPath> loops_;  // every loop of the map
  std::vector<tracking::LoopPath> loop_;  // per train, once known
  struct Link {            // a train's sensor data
    uint32_t samples = 0;
    float gap_s = 0, gap_cm = 0;  // none for this long; driven meanwhile (speed model)
    bool silent = false;
    float pos = 0;         // the last sure place on its loop
    float since_cm = 0;    // driven since then
  };
  std::vector<Link> link_;
  void listen(float dt, int i, const RunIn& in);
  std::vector<ZonePass> switches_of(const tracking::LoopPath& l, const TrainSize& s) const;
  void put_before_switch(int i, const RunIn& in);
  Crossing x_;
  ZoneMap zones_;
  // the train being started
  int cur_ = 0;
  float t_ = 0, sure_for_ = 0, still_ = 0;
  std::vector<std::pair<int, int>> seen_;  // (segment, direction) of runs, in order
  bool left_ = false;                      // it has been in a switch since
  float gone_cm_ = 0;                      // driven since
  std::vector<ZonePass> before_;           // every switch on its loop
  bool gate_set_ = false;
  bool virtual_ = false;
  float virtual_pos_ = 0;
};

}  // namespace coord
