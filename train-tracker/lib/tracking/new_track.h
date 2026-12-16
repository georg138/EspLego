#pragma once
#include <cstdint>
#include <vector>

#include "graph_locator.h"

namespace tracking {

// Track the train drives that the graph does not know yet, drawn from the
// moment it leaves the known track (a switch set the other way), long before
// a lap through it is found and placed.
//
// One pose, kept by dead reckoning (gyro heading minus an offset, the speed
// in curves, x the straight factor on straights) and held on track:
//  - KNOWN: on the graph's track. Each step the pose is put back onto the
//    nearest track running its way, and in curves the heading difference
//    moves it along (the heading fixes the position there). Its own
//    continuity keeps it right where the graph locator, after a reseed, is
//    not sure yet. When the locator is sure and agrees, the pose and the
//    offset are taken from it. A heading that stays off the track's: the
//    train left it -> NEW.
//  - NEW: a trail of points, free dead reckoning. Back on known track (near
//    it, running its way, for rejoin_cm; or the locator sure and agreeing
//    nearby) -> KNOWN. Round to its own start (an unknown loop) -> LOOP.
//  - LOOP: followed like known track, on a closed trail's loop; its
//    straights also correct the heading offset (laps one way round let the
//    gyro heading drift).
// Leaving known track or a loop, the other one is tried first (the train
// went from the graph's track onto a drawn loop, or back), only then a new
// trail starts: the figure 8 with only one loop in the graph is followed
// lap after lap, the other loop drawn once.
// Trails in the layout frame. Points on known track are marked so (not
// drawn); after a graph rebuild they are checked again and trails the graph
// now covers are dropped.
class NewTrack {
 public:
  struct Params {
    float step_cm = 3.0f;  // point spacing
    // gyro vs track heading (smoothed): still on that track. Entering the
    // R56 the locator lags ~13 deg for a second; a switch's other route
    // shows 20-40.
    float agree_deg = 16.0f;
    float agree_tau_s = 0.5f;  // smoothing of that difference
    float hold_cm = 20.0f;     // KNOWN: track this near is where the pose is
    float hold_deg = 30.0f;
    float pos_gain = 2.0f, max_slide_cms = 100.0f, curve_deg_cm = 0.8f;
    float sync_cm = 50.0f;     // the locator (sure, agreeing) this near: take its pose
    float resync_s = 3.0f;     // ...farther, but sure and agreeing this long: take it too
    float same_way_deg = 60.0f;  // ...only when its heading offset is ours this near
    float rejoin_cm = 60.0f;   // NEW: this long near known track, its way: back on it
    float rejoin_near_cm = 15.0f, rejoin_deg = 12.0f;
    float loop_offset_gain = 0.3f;  // 1/s
    float min_new_cm = 60.0f;  // less new track than this: noise, dropped (a branch is longer)
    float known_cm = 8.0f, known_deg = 30.0f;  // a point this near known track is on it
    // After a graph rebuild: a trail whose new points lie this near the
    // graph's track (this share of them) is that track, found by a lap now
    // (dead reckoning leaves it 10-25 cm off): dropped.
    float covered_cm = 30.0f;
    float covered_share = 0.8f;
    float close_cm = 15.0f, close_deg = 40.0f, close_after_cm = 150.0f;
    // NEW for this long without closing or rejoining: dead reckoning is
    // lost; dropped, start over where the locator is sure again.
    float give_up_cm = 600.0f;
    float straight_factor = 1.12f;
    float default_speed = 40.0f;
    int max_pts = 600;  // per trail (18 m)
    int max_trails = 4;
  };
  struct Pt {
    float x, y, h;  // layout frame
    uint8_t kind;   // TrackGraph::Kind (STRAIGHT, R40, R56)
    bool known;     // on track the graph has
  };
  struct Trail {
    std::vector<Pt> pts;
    float new_cm = 0;  // length off the known track
    bool closed = false;
    int loop_from = 0;  // closed: the loop is pts[loop_from..end]
  };
  enum State : uint8_t { NONE, KNOWN, NEW, LOOP };

  void set_params(const Params& p) { p_ = p; }
  void reset();
  // The train was moved by hand: ends the trail being drawn (kept if long enough) and waits
  // for the locator to be sure again.
  void lose();
  // One IMU sample. kind: what the train is in now (straight/R40/R56).
  void update(float dt, float heading_deg, float curve_speed_cms, uint8_t kind, bool moving,
              const GraphLocator& g);
  // The graph changed: re-mark points, drop trails it covers now.
  void recheck(const GraphLocator& g);

  const std::vector<Trail>& trails() const { return trails_; }
  State state() const { return st_; }
  // On track the graph does not have (a trail or its loop).
  bool off() const { return st_ == LOOP || (st_ == NEW && !last_known_); }
  bool pose(float* x, float* y, float* hdg) const;

 private:
  void add_point(uint8_t kind, const GraphLocator& g);
  void start_trail(uint8_t kind, const GraphLocator& g);
  void end_trail();
  bool hold(const GraphLocator& g, float dt, float heading);       // KNOWN; false: left it
  bool follow(const Trail& t, float dt, float heading, float d);  // LOOP; false: left it
  bool enter_loop(int skip, float near_cm);  // onto a closed trail here (not trail `skip`)
  bool enter_known(const GraphLocator& g, float near_cm);

  Params p_;
  std::vector<Trail> trails_;
  State st_ = NONE;
  float x_ = 0, y_ = 0, h_ = 0, off_ = 0;
  float since_pt_ = 0;       // cm since the last point
  float err_ = 0;            // smoothed heading difference to the track held
  float lerr_ = 0;           // smoothed heading difference to the locator's track
  float sync_for_ = 0;       // s the locator was sure and agreeing, away from the pose
  float near_run_ = 0;       // NEW: cm near known track, its way
  bool last_known_ = false;  // the newest point lies on known track
  float fs_ = 0;             // LOOP: point index (fractional)
  int loop_ = -1;            // LOOP: the trail
};

}  // namespace tracking
