#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include "lap_finder.h"

namespace tracking {

// The lap found by LapFinder laid out as track pieces: each curve becomes
// pieces x 22.5 deg of R40 (32 cm) or R56 (44.8 cm), each gap between curves a
// straight of whole 16-stud pieces from the time it took. Units cm and deg,
// x right, y up, heading counter-clockwise from +x; the lap starts at the
// origin, turned so the track's diameter lies along x.
class TrackMap {
 public:
  struct Params {
    float r40_cm = 32.0f;
    float r56_cm = 44.8f;
    float piece_cm = 12.8f;  // one straight piece (16 studs)
    // Lap positions' mean accel radii this far apart (ratio) are two radii.
    float radius_gap = 1.15f;
    // A one-piece kink reading at least this is a switch (29-30), below an
    // R40 piece (21-23.5).
    float switch_min_deg = 26.0f;
    // Straights read short by this (the train is faster there than in the
    // curves its speed comes from).
    float straight_speed_factor = 1.12f;
    // With one radius in the lap: R56 above this mean accel radius. Between
    // 32 and 44.8 (geometric mean 37.9) plus ~10 % the car's lean adds.
    float single_split_cm = 41.6f;
  };
  struct Elem {
    bool curve = false;
    bool wide = false;      // R56
    bool kink = false;
    // A kink drawn as a switch's diverging route (R40 S-bend, 36.87 out,
    // 14.37 back): any kink not right behind an opposite kink.
    bool sw = false;
    // Two switches' diverging routes in a row (the figure 8's junction): one
    // curve that read a piece more than it turns, drawn as both S-bends.
    bool pair = false;
    bool trailing = false;  // a switch driven from its branch: S-bend reversed
    int pieces = 0;         // curve pieces or straight pieces
    int seen_pieces = 0;    // curves: as the segmenter counted them (before the lap's correction)
    float turn_deg = 0;     // signed, curves only
    float len_cm = 0;
    float x = 0, y = 0, hdg_deg = 0;  // start
    float speed_cms = 0;    // straights: speed measured around them
    int min_pieces = 0;     // straights: 1 where a valley split shows one
  };

  void set_params(const Params& p) { p_ = p; }
  void clear() { elems_.clear(); curve_elem_.clear(); }
  // Lays out the lap the finder holds now; false (and empty) if there is none.
  bool build(const LapFinder& f);

  bool valid() const { return !elems_.empty(); }
  const std::vector<Elem>& elems() const { return elems_; }
  int curve_elem(int j) const { return j >= 0 && j < int(curve_elem_.size()) ? curve_elem_[j] : -1; }
  // The straight element before lap curve j, or -1 when the curves touch.
  int straight_before(int j) const;
  float min_x() const { return min_x_; }
  float min_y() const { return min_y_; }
  float max_x() const { return max_x_; }
  float max_y() const { return max_y_; }
  float closure_cm() const { return closure_cm_; }
  // Largest distance between two points of the track; the drawing is turned
  // so it lies along x (so width() is about it, height() the size across).
  float diameter_cm() const { return diameter_cm_; }
  float width_cm() const { return max_x_ - min_x_; }
  float height_cm() const { return max_y_ - min_y_; }
  float rotation_deg() const { return rot_deg_; }  // gap left between lap end and start
  float length_cm() const { return length_cm_; }
  int straight_pieces() const;

  // Point and heading at fraction t (0..1) of element i.
  void point_at(int i, float t, float* x, float* y, float* hdg_deg) const;

  // The same lap driven the other way round: elements in reverse order,
  // turns negated, switches facing <-> trailing.
  void reversed(TrackMap* out) const;

  // The same lap started at its curve j (with the straight before it), its first element
  // heading rot_deg.
  void started_at(int j, float rot_deg, TrackMap* out) const;

  // Text form (a saved layout): appended to out; load reads it from *p and
  // moves *p past it. Positions are recomputed, not stored.
  void save(std::string* out) const;
  bool load(const char** p);
  // A lap given as pieces (fitted to a photo, lib/tracking/piece_fit): lengths
  // come from the pieces, positions are walked from the origin heading rot_deg.
  void set_elems(const std::vector<Elem>& elems, float rot_deg);

 private:
  void walk(float* end_x, float* end_y);  // fills x/y/hdg of every element

  Params p_;
  std::vector<Elem> elems_;
  std::vector<int> curve_elem_;
  float min_x_ = 0, min_y_ = 0, max_x_ = 0, max_y_ = 0;
  float closure_cm_ = 0, length_cm_ = 0;
  float rot_deg_ = 0;  // heading of the lap's first element
  float diameter_cm_ = 0;
};

}  // namespace tracking
