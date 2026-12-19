#pragma once
#include <cstdint>
#include <deque>
#include <string>

#include "lap_finder.h"
#include "lap_stats.h"
#include "new_track.h"
#include "graph_locator.h"
#include "track_layout.h"
#include "track_map.h"
#include "radius_est.h"
#include "segmenter.h"
#include "speed_model.h"
#include "stop_program.h"
#include "yaw_filter.h"

namespace tracking {

// The one processing chain: live IMU samples and SD replay both go through
// feed(), so replayed runs show exactly what live ones would.
class Pipeline : public StopSource {
  TrackLayout own_layout_;  // before `layout`, which refers to it unless a shared one is given

 public:
  Pipeline() : layout(own_layout_) {}
  // A pipeline on a layout it does not own (Fleet: every train adds to and locates on one).
  // The owner calls relink() on the others when graph_version() of one changed.
  explicit Pipeline(TrackLayout& shared) : layout(shared) {}
  Pipeline(const Pipeline&) = delete;
  Pipeline& operator=(const Pipeline&) = delete;

  static constexpr int kHistN = 200;          // yaw-rate graph: 200 x 50 ms = 10 s
  static constexpr float kHistBinS = 0.05f;
  static constexpr size_t kMaxSegments = 40;

  // Clears all results, keeps parameters, expected kinks, lap mode. keep_layout: not the
  // layout either (a shared one outlives one train's restart; the caller relinks).
  void reset(bool keep_layout = false);
  // Forgets the map only: laps, routes, layout, drawn new track, station,
  // freeze. Keeps the gyro calibration, its learned scale and the curves.
  void clear_map();
  void feed(const Sample& s);
  // Radius of the curve in progress: the accel estimate when valid, else the
  // segmenter's turn-rate clusters.
  Radius live_radius(bool* certain) const;
  void lap_mark() { laps.mark(yaw.heading_deg(), last_t_us_); }

  YawFilter yaw;
  Segmenter seg;
  RadiusEstimator radius;
  LapStats laps;
  LapFinder lapfind;
  TrackMap map;  // the last found lap laid out as pieces, rebuilt on every lap
  TrackLayout& layout;  // every lap found so far, combined where they share curves
  GraphLocator gloc;   // the train on the layout's track graph, by its heading
  NewTrack fresh;      // track driven off the known graph, before a lap has it
  // Where the train is on the map now; false while there is no map or the
  // current curve does not fit it.
  bool train_on_map(float* x, float* y, float* hdg_deg) const;
  // Which known route (layout index) the train is on, from the curves driven
  // most recently, even while no lap repeats (switches thrown); -1 if not
  // known. Its position there, in that route map's frame.
  int located_route() const { return loc_route_; }
  bool train_on_route(float* x, float* y, float* hdg_deg) const;
  // The layout as text (to keep it across a reboot), and back: the graph
  // locator then looks for the train on it (header "finding" until sure).
  // layout_version() changes whenever the layout does (save it then).
  // `extra`: lines written between the header and the layout (Fleet's "gyro2"); load_layout
  // reads a "gyro2 <scale> <laps>" line into k2/laps2 when given, else skips it.
  std::string save_layout(const std::string& extra = std::string()) const;
  bool load_layout(const std::string& text, float* k2 = nullptr, int* laps2 = nullptr);
  // Counts the times the layout's track graph was given to the locator (a lap added, a
  // layout loaded): another train on the same layout then calls relink().
  uint32_t graph_version() const { return graph_version_; }
  void relink();  // the shared layout changed under this train: locate/draw on its new graph
  // The shared layout was replaced (loaded): start locating on it from scratch.
  void adopt_layout(bool loaded, bool frozen);
  void restore_scale(float k, int laps);  // the gyro scale saved with a layout
  uint32_t layout_version() const { return layout_version_; }
  bool layout_loaded() const { return layout_loaded_; }  // came from a saved one
  // A saved layout the laps driven do not fit (two in a row could not be
  // placed onto it): the track was probably rebuilt; RESET to relearn.
  bool layout_mismatch() const { return !frozen_ && layout_loaded_ && unplaced_laps_ >= 2; }
  // The last lap found was a new route but every route slot holds a placed one.
  bool layout_full() const { return !frozen_ && last_add_ == TrackLayout::FULL; }
  // Frozen: the layout is fixed (laps found change nothing, no new track is
  // drawn) and the train is taken to be on it: the graph locator's best
  // place is where it is. Saved with the layout; only with a placed one.
  void set_frozen(bool f);
  bool frozen() const { return frozen_; }
  // The layout came from a photo ("photo 1" in its text) and no train has been driven
  // on it yet (located on it for kPhotoProvenCm): saved with it; unfreezing, clearing or
  // a new layout ends it.
  bool from_photo() const { return from_photo_; }
  static constexpr float kPhotoProvenCm = 300.0f;
  // Laps used so far to learn yaw.scale() (gyro scale correction).
  int scale_laps() const { return scale_laps_; }
  // A station (layout frame) the train stops at in AUTO (saved with the
  // layout, cleared by reset()).
  bool has_station() const { return station_; }
  float station_x() const { return st_x_; }
  float station_y() const { return st_y_; }
  void set_station(float x, float y);
  void clear_station();
  // Signed distance along the track to the station: + ahead, - just passed
  // (the nearer of the two). False when the locator is not sure or the
  // station is not on the track near enough.
  bool station_distance(float* d) const;
  // AUTO stops (StopSource): the station and the switches ahead, only while
  // the locator is sure.
  bool next_stop(const StopRules& r, int skip_key, float* d, int* key) const override;
  bool stop_distance(const StopRules& r, int key, float* d) const override;
  float speed_cms() const override { return speed_from_drive() ? speed_now() : 0.0f; }
  // The train's speed in curves (cm/s), 0 until a curve showed it.
  float curve_speed() const { return curve_speed_cms_; }
  // The speed setting the hub runs at now (%: AUTO's target, else the
  // effective request the controller reports), or unknown. Once the model
  // has learned it (from curves at a steady setting), the locator moves the
  // train by it at once instead of by the last curve's speed.
  // `level`: the voltage at the motor for that setting (% of 9 V, from the
  // controller's power map and the hub battery: trainlink::motor_level); the
  // model learns and predicts by it, so a draining battery (once the
  // controller's scaling runs out) or a changed min/max is followed at once.
  // Negative: unknown, the setting itself stands in.
  void set_drive(bool known, int pct, float level = -1);
  // Motor off (setting 0, rolled to a stand), yet the train moves: by hand. Nothing driven
  // that way goes into the map, laps or speeds; the position is unsure until the train has
  // driven on and is found again. True from the push until the motor runs.
  bool moved_by_hand() const { return hand_moved_; }
  float drive_level() const { return drv_x_; }
  bool drive_known() const { return drv_known_; }
  // The speed the locator uses now (cm/s, curves; x1.12 on straights).
  float speed_now() const;
  // No samples for dt (a node's radio link): the model goes on alone; the distance (cm, as
  // in curves) the train made by it.
  float coast(float dt);
  bool speed_from_drive() const { return drv_known_ && speed.ready(); }
  SpeedModel speed;  // per train (hub): saved by the firmware

  const std::deque<Segment>& segments() const { return segments_; }
  uint32_t segment_count() const { return seg_total_; }
  int64_t last_t_us() const { return last_t_us_; }
  uint32_t sample_count() const { return n_; }

  // Decimated yaw-rate history, oldest first.
  int hist_size() const { return hist_n_ < kHistN ? hist_n_ : kHistN; }
  float hist_at(int i) const {
    const int n = hist_size();
    return hist_[(hist_head_ - n + i + 2 * kHistN) % kHistN];
  }

 private:
  uint32_t layout_version_ = 0;
  uint32_t graph_version_ = 0;
  bool station_ = false;
  float st_x_ = 0, st_y_ = 0;
  bool layout_loaded_ = false;
  bool frozen_ = false;
  bool from_photo_ = false;
  float photo_sure_cm_ = 0;  // driven while located on the photo's map
  int unplaced_laps_ = 0;  // laps found in a row that did not place onto the layout
  TrackLayout::AddResult last_add_ = TrackLayout::REFRESHED;
  void pool_radius(Segment& s);
  void learn_scale();
  // An unplaced route that NewTrack has drawn as a closed loop (the figure
  // 8's other loop, sharing no curve with the first): placed by that loop.
  void place_by_trails();
  int closed_trails_ = 0;
  bool drv_known_ = false;
  int drv_pct_ = 0;
  float drv_x_ = 0;  // what the model runs on: the level, else |pct|
  int64_t drv_change_us_ = 0;  // when the setting (or knowing it) last changed
  uint32_t speed_learned_ = 0;
  // Place sure: the radius of the curve being driven is the map's (measured, R40
  // is read as R56 now and then: 40 % too fast, and the speed model creeps up).
  float map_curv_ = 0;  // sum over the curve's samples, and how many
  int map_curv_n_ = 0;
  void check_hand(float dt);
  bool motor_off_ = false;        // setting 0 and rolled to a stand since
  bool hand_moved_ = false;
  float off_moving_s_ = 0;        // motor off: how long not standing still, in a row
  float off_heading_ = 0;         // heading when the motor was off and the train stood
  int64_t hand_from_us_ = 0, hand_until_us_ = 0;  // when: curves overlapping it don't count
  uint32_t lapfind_laps_ = 0;
  void locate();
  bool place_on(const TrackMap& m, int newest, float* x, float* y, float* hdg) const;
  int loc_route_ = -1, loc_curve_ = -1;  // route, its curve the newest one matched
  // The curves driven, newest last (the lap finder drops its own on a route
  // change, just when they are needed here).
  std::deque<LapFinder::Curve> recent_;
  float curve_speed_cms_ = 0;  // the train's speed in curves, from the last ones
  // Where the newest located curve ended (display frame). Among equally long
  // matches (a loop of two R8 halves), the one whose previous curve ended
  // there is where the train is: it cannot jump.
  bool have_last_ = false;
  float last_x_ = 0, last_y_ = 0;
  int scale_laps_ = 0;
  float split_cm_now_ = 0;   // current R40/R56 split of the measured radius (0 = params)
  float scale_ = 1.0f;       // measured / true radius, learned from two clusters
  std::deque<Segment> segments_;
  uint32_t seg_total_ = 0, n_ = 0;
  int64_t last_t_us_ = 0;
  float hist_[kHistN] = {};
  int hist_head_ = 0, hist_n_ = 0;
  int64_t bin_t0_ = 0;
  float bin_sum_ = 0;
  int bin_cnt_ = 0;
};

}  // namespace tracking
