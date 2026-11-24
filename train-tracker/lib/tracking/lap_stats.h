#pragma once
#include <string>
#include <vector>

#include "segmenter.h"

namespace tracking {

struct LapResult {
  int index = 0;
  std::string sequence;       // e.g. "S L4 S R1k S"
  float heading_deg = 0;      // integrated heading change over the lap
  float heading_error_deg = 0;  // distance from the nearest multiple of 360
  int kinks = 0;
  float duration_s = 0;
};

class LapStats {
 public:
  enum class Mode : uint8_t { MANUAL, AUTO };

  void set_mode(Mode m) { mode_ = m; }
  Mode mode() const { return mode_; }
  void set_expected_kinks(int n) { expected_ = n < 0 ? 0 : n; }
  int expected_kinks() const { return expected_; }
  void reset();

  // Segments in order, as the segmenter emits them.
  void on_segment(const Segment& s);
  // Call with every new heading; in AUTO mode closes a lap each time the heading
  // has changed by +-360 deg since the lap started. If a curve is in progress
  // then, the lap closes when that curve is emitted so it stays in this lap.
  void on_heading(float heading_deg, int64_t t_us, bool in_curve);
  // MANUAL lap mark (also usable in AUTO mode).
  void mark(float heading_deg, int64_t t_us);

  const std::string& current_sequence() const { return cur_seq_; }
  int current_kinks() const { return cur_kinks_; }
  int lap_count() const { return laps_; }
  const std::vector<LapResult>& history() const { return history_; }  // newest last
  bool has_last() const { return !history_.empty(); }
  const LapResult& last() const { return history_.back(); }

  // Totals over all laps closed so far (the go/no-go numbers).
  // Detected kinks beyond the expected count don't inflate the rate.
  float kink_rate_pct() const;   // -1 when no kinks were expected
  float mean_heading_error_deg() const;
  int total_kinks_detected() const { return det_total_; }
  int total_kinks_expected() const { return exp_total_; }

 private:
  void close_lap(float heading_deg, int64_t t_us);

  Mode mode_ = Mode::MANUAL;
  int expected_ = 0;
  int laps_ = 0;
  std::string cur_seq_;
  int cur_kinks_ = 0;
  float lap_start_heading_ = 0;
  int64_t lap_start_t_ = 0;
  bool started_ = false;
  bool pending_close_ = false;
  float last_heading_ = 0;
  int64_t last_t_ = 0;
  // sums over the current lap, for AUTO mode's error measure
  float seg_raw_sum_ = 0, seg_round_sum_ = 0;

  std::vector<LapResult> history_;
  int det_total_ = 0, exp_total_ = 0, hit_total_ = 0;
  double err_sum_ = 0;
};

}  // namespace tracking
