#pragma once
#include <cstdint>
#include <deque>
#include <string>

#include "segmenter.h"

namespace tracking {

// Finds the lap in the stream of curves: the shortest run of curves that
// repeats exactly and turns by a whole number of 360 deg (0 for a figure 8).
// Straights are left out, since short ones between curves are often not seen.
class LapFinder {
 public:
  struct Params {
    int max_curves = 96;       // history kept for the search
    float tol_deg = 25.0f;     // a lap's angle sum vs. the nearest k x 360
  };

  void set_params(const Params& p) { p_ = p; }
  void reset() { *this = LapFinder(p_); }
  LapFinder() = default;
  explicit LapFinder(const Params& p) : p_(p) {}

  // The curves from here on do not follow on from the ones before (the train was moved by
  // hand): no lap across the break. laps() keeps counting.
  void break_run() {
    c_.clear();
    period_ = repeats_ = turns_ = since_ = 0;
  }

  // Curves only, in order.
  void on_curve(const Segment& s);

  bool found() const { return period_ > 0; }
  int period() const { return period_; }         // curves per lap
  int repeats() const { return repeats_; }       // laps in a row that matched (>= 2 once found)
  int turns() const { return turns_; }           // lap angle / 360 (0, +-1, +-2)
  // Laps closed so far: increments each time another full lap matched.
  uint32_t laps() const { return laps_; }
  float last_lap_deg() const { return last_lap_deg_; }  // measured angle sum of that lap
  std::string sequence() const;                  // the lap, e.g. "L1k R1k L4 L4 L8w"

  struct Curve {
    SegType type;
    int pieces;
    bool kink;
    bool wide;       // R56 and certain
    bool sure;       // radius tag certain
    float angle_deg;
    float rate_dps;       // mean |yaw rate|
    bool valley_before;
    int64_t t0_us, t1_us; // start / end
    float rate_steady_dps;  // |yaw rate| of the steady part
    float speed_accel_cms;  // from centripetal accel, 0 = none (reads high)
    float radius_cm;        // measured (accel), 0 = not valid
    int64_t center_us;      // |rate|-weighted centre in time
  };
  // Curve j (0..period-1, in sequence() order) of the lap `back` laps before
  // the most recent full one; null when that far back is not kept.
  const Curve* lap_curve(int j, int back = 0) const;
  // The curve just before it (previous lap's last for j = 0), or null.
  const Curve* before(int j, int back = 0) const;
  int laps_kept() const;   // full laps available for lap_curve()
  // Position of the newest curve in the lap (0..period-1), -1 if no lap.
  int phase() const;
  const Curve* newest() const { return c_.empty() ? nullptr : &c_.back(); }
  const std::deque<Curve>& history() const { return c_; }  // oldest first
  static bool same(const Curve& a, const Curve& b);

 private:
  bool repeats_at(int p) const;  // the last p curves equal the p before them
  float sum_last(int p) const;
  void search();

  Params p_;
  std::deque<Curve> c_;
  int period_ = 0, repeats_ = 0, turns_ = 0, since_ = 0;
  uint32_t laps_ = 0;
  float last_lap_deg_ = 0;
};

}  // namespace tracking
