#pragma once
#include <cstdint>
#include <deque>

#include "lap_finder.h"
#include "lap_stats.h"
#include "track_layout.h"
#include "track_map.h"
#include "radius_est.h"
#include "segmenter.h"
#include "yaw_filter.h"

namespace tracking {

// The one processing chain: live IMU samples and SD replay both go through
// feed(), so replayed runs show exactly what live ones would.
class Pipeline {
 public:
  static constexpr int kHistN = 200;          // yaw-rate graph: 200 x 50 ms = 10 s
  static constexpr float kHistBinS = 0.05f;
  static constexpr size_t kMaxSegments = 40;

  void reset();  // clears all results, keeps parameters, expected kinks, lap mode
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
  TrackLayout layout;  // every lap found so far, combined where they share curves
  // Where the train is on the map now; false while there is no map or the
  // current curve does not fit it.
  bool train_on_map(float* x, float* y, float* hdg_deg) const;
  // Laps used so far to learn yaw.scale() (gyro scale correction).
  int scale_laps() const { return scale_laps_; }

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
  void pool_radius(Segment& s);
  void learn_scale();
  uint32_t lapfind_laps_ = 0;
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
