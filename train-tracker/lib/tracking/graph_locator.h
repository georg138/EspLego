#pragma once
#include <cstdint>
#include <vector>

#include "loop_path.h"
#include "track_graph.h"

namespace tracking {

// Follows the train on the track graph by its heading, for any setting of
// the switches (also combinations never driven as a lap). A handful of
// hypotheses (segment, direction, position) advance with the speed; at a
// switch's points end one splits into both routes, an exit nobody drove ends
// it. Each compares the gyro heading with the track's heading where it is:
// in curves the difference moves it along the track (the heading fixes the
// position there), on straights it slowly settles its own heading offset
// (gyro zero and drift). Their recent squared heading error ranks them.
//
// Speed: one for all, from the steady turn rate x radius of the curves
// driven (given by the pipeline); x straight_factor on straights (the train
// is faster there).
class GraphLocator {
 public:
  struct Params {
    int max_hyp = 24;
    float seed_step_cm = 20.0f;  // spacing of fresh hypotheses
    float tau_s = 3.0f;          // memory of the heading error
    float pos_gain = 2.0f;       // 1/s, curves: heading error -> position
    float max_slide_cms = 100.0f;  // how fast that may move it
    // 1/s, straights: heading error -> offset. Slow: the gyro's offset hardly
    // drifts, and a fast one lets wrong places (another loop driven the other
    // way round) fit as well as the right one.
    float offset_gain = 0.05f;
    // ...but a fresh hypothesis's offset (taken from the heading when it was
    // seeded, maybe in a curve: up to ~15 deg off) settles fast first:
    // + young_gain * exp(-age / young_s).
    float young_gain = 0.5f, young_s = 4.0f;
    float curve_deg_cm = 0.8f;   // more curvature than this is "in a curve"
    float straight_factor = 1.12f;
    float default_speed = 40.0f;  // cm/s until a curve has shown it
    // Sure: the best's rms heading error below sure_err_deg, and every
    // hypothesis more than apart_cm away worse by sure_ratio (rms). Real
    // runs: the right place ~8-13 deg, the next one elsewhere ~20.
    float sure_err_deg = 15.0f;
    float sure_ratio = 1.4f;
    float lost_err_deg = 25.0f;   // all worse than this for lost_s: start over
    float lost_s = 2.0f;
    // Not sure for this long and the best worse than sure_err_deg: fresh
    // hypotheses everywhere too (the right one may have been pruned early).
    float unsure_s = 3.0f;
    float apart_cm = 40.0f;       // other good hypotheses farther away: unsure
    // On a loop: while the best's rms error is above refine_err_deg, the same place with its
    // heading offset +-refine_deg and half of it is tried along, every refine_s. A lock made
    // in a curve can settle ~15 deg off and stay (8-12 cm along the curves).
    // Straights, on a loop: no other track to mistake for it, so the offset follows faster. A
    // loop turns one way only: 0.5 % of gyro scale error is ~0.2 deg/s there, and an offset
    // that lags behind puts the train that far off in the curves.
    float loop_offset_gain = 0.8f;
    float refine_err_deg = 10.0f, refine_deg = 12.0f, refine_s = 3.0f;
    // Kept to a loop or placed: a look-alike elsewhere must fit worse by this much (rms),
    // whatever the ratio. The two halves of an oval differ by noise only.
    float apart_deg = 5.0f;
    float off_s = 0.4f;           // off_loop(): the other branch fits better this long
  };
  struct Hyp {
    int seg = 0, dir = 1;
    float s = 0, offset = 0, speed = 0, cost = 0, age = 0;
    bool off = false;  // left the loop given by set_loop() at a switch
  };

  void set_params(const Params& p) { p_ = p; }
  void reset();
  // A new graph: segments rebuilt; hypotheses reseeded (near the last best
  // place if there was one).
  void set_graph(const TrackGraph& g);
  // One IMU sample: heading (gyro, deg, left +), the train's speed in curves
  // (cm/s, 0 = not known yet).
  void update(float dt, float heading_deg, float speed_cms, bool moving);

  // The train was moved by hand: not sure any more (the last place stays as best()), and once
  // it moves again it is looked for on the whole track. If the place was sure, its heading
  // offset still holds (the gyro turned along), so only places facing that way are tried
  // first: an oval's two halves stay apart.
  void lose();

  // Every closed way round the graph, each direction its own (at most max).
  std::vector<LoopPath> loops(size_t max = 32) const;
  // The train keeps to this loop (its switches are never thrown): it is only
  // looked for there, going that way. nullptr: anywhere again. A new graph
  // drops it. The other branches at its switches are still followed, apart
  // from the rest, to notice a train that took one: off_loop().
  void set_loop(const LoopPath* loop);
  const LoopPath& loop() const { return loop_; }
  bool on_loop() const { return loop_.valid(); }
  // Sure evidence that the train left the loop at a switch: that branch fits
  // its heading, the loop does not. Stays until set_loop() / lose().
  bool off_loop() const { return off_loop_; }
  // The best place as a position on the loop (cm); false without one.
  bool loop_pos(float* cm) const;
  // The best place: its segment and direction (LoopPath::find).
  bool best_seg(int* seg, int* dir) const;

  // The train is at one of these places (hand-placed there, or reckoned): only they are
  // tried, with the heading as it is now. Until set_loop() nothing else is looked for.
  struct Place {
    int seg = 0, dir = 1;
    float s = 0;
  };
  void place(const std::vector<Place>& at);
  // The place on a loop at cm (wraps).
  static Place place_on(const LoopPath& loop, float cm);

  bool valid() const { return !hyp_.empty(); }
  bool sure() const { return sure_; }
  // Best hypothesis: layout frame pose, and the run it is on (-1: in a switch).
  bool best(float* x, float* y, float* hdg) const;
  int best_run() const;
  // The track's curvature at the best place (deg/cm, without sign); 0 on straights.
  float best_curvature() const;
  // The best hypothesis's heading offset: gyro heading = track heading + this.
  float best_offset() const { return hyp_.empty() ? 0.0f : hyp_[0].offset; }
  // Is there track within max_cm of (x, y), running along hdg (either way,
  // +-max_deg)? Layout frame.
  bool near_track(float x, float y, float hdg, float max_cm, float max_deg) const;
  // The nearest point of track to (x, y) running along hdg (either way,
  // +-max_deg), within max_cm: its pose (heading turned to travel along hdg)
  // and curvature (deg/cm, left +, for that direction of travel).
  bool nearest(float x, float y, float hdg, float max_cm, float max_deg, float* px, float* py,
               float* ph, float* k) const;
  const std::vector<Hyp>& hypotheses() const { return hyp_; }
  // Distance along the track from the best place to the track point nearest
  // (x, y) (within snap_cm): sign +1 ahead (the way the train runs), -1
  // behind. At switches every branch is followed and the nearest counts
  // (the switch setting is not known). False if none within max_cm.
  bool distance_to(float x, float y, int sign, float max_cm, float* d,
                   float snap_cm = 25.0f) const;
  // Distance along the track ahead from the best place to the next switch
  // end the train will enter: at its points end (a split, facing: the route
  // divides there) and/or at an exit (trailing: routes merge). Every branch is
  // followed; the nearest end of an enabled kind counts, at least min_cm
  // ahead, not skip_node, and only only_node if >= 0. node = switch * 3 +
  // port (0 = points end). A switch the train is inside does not count.
  bool distance_to_switch(float max_cm, bool split, bool trail, float min_cm, int skip_node,
                          int only_node, float* d, int* node) const;

 private:
  struct Seg {
    std::vector<float> x, y, h, k;  // every cm: pose, curvature deg/cm
    float len = 0;
    int n0 = -1, n1 = -1;  // node at s = 0 / len: switch * 3 + port
    int run = -1, sw = -1;
    bool loop = false;
  };
  void pose(const Seg& g, float s, float* x, float* y, float* h, float* k) const;
  // Where a hypothesis leaving segment `from` at node `node` can go.
  void next(int from, int node, std::vector<std::pair<int, int>>* out) const;  // (seg, dir)
  void seed(float heading_deg, bool near_last, bool keep = false);
  void prune();
  bool allowed(int seg, int dir) const { return !loop_.valid() || loop_.find(seg, dir) >= 0; }

  Params p_;
  std::vector<Seg> seg_;
  std::vector<Hyp> hyp_;
  bool sure_ = false;
  bool have_last_ = false;
  float last_x_ = 0, last_y_ = 0, last_h_ = 0;
  float heading_ = 0;  // latest gyro heading
  bool need_seed_ = false, seed_near_ = false;
  bool lost_ = false, lost_offset_ok_ = false;  // lose()
  float lost_for_ = 0;
  float unsure_for_ = 0;
  LoopPath loop_;
  std::vector<Place> place_;  // place(): taken up with the next heading
  bool placed_ = false;
  bool off_loop_ = false;
  float off_for_ = 0;
  float refine_in_ = 0;
};

}  // namespace tracking
