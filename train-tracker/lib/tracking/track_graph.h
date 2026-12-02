#pragma once
#include <cstdint>
#include <functional>
#include <vector>

#include "track_map.h"

namespace tracking {

// The layout as a graph: switches, and the runs of track between their ends.
// Built from the placed routes (laps): every switch a route drives through
// its diverging route is a switch here (seen in several routes: merged by
// place); each route is cut wherever it passes a switch, also straight
// through one (found by geometry), and the pieces between two cuts are a
// run. A run seen in several routes is kept once, its straights averaged and
// fitted so it ends exactly at the switch end it leads to. A route that
// passes no switch is a closed loop run of its own. Switch ends no route
// ever left by are "unexplored".
//
// Layout frame, cm / deg. A LEGO switch: points end (port 0) at the toe,
// straight exit (port 1) 25.6 cm (32 studs) along its axis, diverging exit
// (port 2) at the end of its R40 S-bend (36.87 out, 14.37 back, 22.5 net).
class TrackGraph {
 public:
  enum Kind : uint8_t { STRAIGHT, R40, R56, SWITCH, STUB };
  struct Switch {
    float x = 0, y = 0;  // toe
    float th = 0;        // axis: heading from the toe into the switch
    int side = 1;        // +1 diverges to the left, -1 right
    int seen = 0;        // observations merged
  };
  struct Piece {
    float len_cm = 0;
    float turn_deg = 0;  // 0 = straight
    float r_cm = 0;
    Kind kind = STRAIGHT;
  };
  struct Run {
    int a = -1, pa = 0, b = -1, pb = 0;  // from switch a's port pa to b's pb
    bool loop = false;                   // a closed loop without switches
    float x0 = 0, y0 = 0, h0 = 0;        // start pose (loops; else port a's)
    std::vector<Piece> pieces;
    int seen = 0;
    float closure_cm = 0;  // how far its end misses port b after fitting
  };
  struct RouteView {
    const TrackMap* map;
    float c, s, tx, ty;  // route frame -> layout frame
  };
  struct Params {
    float merge_cm = 15.0f, merge_deg = 25.0f;  // same switch
    float pass_cm = 10.0f, pass_deg = 15.0f;    // passing a switch straight
  };

  void set_params(const Params& p) { p_ = p; }
  void clear();
  void build(const std::vector<RouteView>& routes);

  const std::vector<Switch>& switches() const { return sw_; }
  const std::vector<Run>& runs() const { return runs_; }
  bool connected(int sw, int port) const;
  int unexplored() const;  // switch ends no run leaves from
  // Port pose, heading pointing out of the switch.
  static void port_pose(const Switch& s, int port, float* x, float* y, float* h);
  // Every line to draw (layout frame), sampled ~3 cm.
  void lines(const std::function<void(float, float, float, float, Kind)>& out) const;

 private:
  Params p_;
  std::vector<Switch> sw_;
  std::vector<Run> runs_;
};

}  // namespace tracking
