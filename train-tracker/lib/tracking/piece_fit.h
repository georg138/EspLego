#pragma once
#include <string>
#include <vector>

#include "track_layout.h"
#include "track_map.h"

namespace tracking {

// LEGO pieces fitted to a loop drawn in cm (from a photo, lib/photo): the
// track the train drives round once, as a TrackMap like a learned lap, so the
// layout, graph, crossings and locator work on it unchanged.
//
// The pieces: a straight (12.8 cm), one 22.5 deg piece of R40 or R56 left or
// right, or at a switch's points its diverging S-bend (entered at the points or
// from the branch). The drawing's heading along its length is matched by a
// chain of them (dynamic programming, see piece_fit.cpp), which must turn by
// whole turns; fewer elements are preferred.
struct FitPt {
  float x, y;
  float w = 1;  // how much the point counts: 0 = only fills a gap (e.g. beside a switch)
};

// Where a loop takes a switch's diverging branch: out of the points (facing, the S-bend
// starts there) or into them (trailing, it ends there).
struct MustSwitch {
  float x, y;
  bool facing;
};

struct FitParams {
  float switch_near_cm = 10.0f;  // a diverging S-bend starts / ends this near a switch's points
  // Each new element (a curve starting, a radius or direction change, a switch) costs this
  // much (deg^2 x cm of heading error), so a curve is not drawn as a mix of R40 and R56
  // pieces to follow noise.
  float element_cost = 200.0f;
  // The drawing's scale is not exact (from the track's width in the photo): it is tried
  // at scale_lo..scale_hi in steps of scale_step, the same for all loops of a photo.
  // Equal: that scale only.
  float scale_lo = 0.9f, scale_hi = 1.1f, scale_step = 0.0125f;
  // Then each loop alone within +-loop_scale of that (a photo's tilt is not undone exactly,
  // so a loop far from another can look a few % larger). 0: one scale for all.
  float loop_scale = 0.0f;
  // A loop's MustSwitch without its S-bend there costs this much (in the position check).
  float must_cost = 2000.0f;
};

struct FitResult {
  bool ok = false;
  TrackMap map;                  // starts at the beginning of a straight, rot = its heading
  float scale = 1;               // drawing x scale = cm: the frame of start, guide
  float start_x = 0, start_y = 0;  // where the map's origin lies (drawing x scale)
  float rms_cm = 0, max_cm = 0;  // fitted track against the drawing
  float closure_cm = 0;          // the pieces' own gap at the end (0 for real track)
  std::vector<TrackLayout::GuidePt> guide;  // the drawing (x scale), every ~6 cm, for TrackLayout
  float score = 0;               // how well it fits in position: lower is better
  std::string why;               // when !ok
};

// `loop`: closed, in driving order, points any distance apart (the last joins
// the first). `switches`: where switches' points ends are; the fit may use their
// diverging route there (or drive straight through).
FitResult fit_loop(const std::vector<FitPt>& loop, const std::vector<FitPt>& switches,
                   const FitParams& fp = FitParams(),
                   const TrackMap::Params& mp = TrackMap::Params());

// "s1 L4 s2 L4 s7 W8 s0 R1k s0 P2": straights s<n>, curves L/R (R40) or W/V
// (R56, left/right) with pieces, k a kink, F/T a switch's S-bend facing /
// trailing, P/Q the junction pair (left/right). For tests and reports.
std::string describe(const TrackMap& m);

// Several loops of one drawing (all drivable laps of a photo): one scale for all of them.
std::vector<FitResult> fit_loops(const std::vector<std::vector<FitPt>>& loops,
                                 const std::vector<FitPt>& switches,
                                 const FitParams& fp = FitParams(),
                                 const TrackMap::Params& mp = TrackMap::Params());
// ... knowing, per loop, where it takes a switch's diverging branch (from the photo's track
// graph): the fit uses an S-bend there, facing or trailing as given, and nowhere else (or
// pays must_cost).
std::vector<FitResult> fit_loops(const std::vector<std::vector<FitPt>>& loops,
                                 const std::vector<FitPt>& switches,
                                 const std::vector<std::vector<MustSwitch>>& must, const FitParams& fp,
                                 const TrackMap::Params& mp = TrackMap::Params());

}  // namespace tracking
