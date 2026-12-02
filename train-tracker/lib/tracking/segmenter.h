#pragma once
#include <cstdint>
#include <deque>

namespace tracking {

enum class SegType : uint8_t { STRAIGHT, CURVE_L, CURVE_R };
enum class Radius : uint8_t { R40, R56 };

constexpr float kPieceDeg = 22.5f;  // one LEGO R40 / BlueBrixx R56 curve piece

struct Segment {
  SegType type = SegType::STRAIGHT;
  float angle_deg = 0;       // raw integrated angle, signed (left +)
  float angle_rounded = 0;   // snapped to 22.5 deg steps
  int pieces = 0;            // |angle_rounded| / 22.5
  float mean_rate = 0;       // mean |yaw rate| deg/s (0 for straights)
  float duration_s = 0;
  bool kink = false;         // one-piece curve: possibly a switch branch
  bool valley_before = false;  // split from the curve before at a rate dip (one straight piece)
  Radius radius = Radius::R40;
  bool radius_certain = false;  // false = only one rate cluster seen, R40 assumed
  // From the centripetal acceleration (RadiusEstimator, set by Pipeline);
  // when valid it decides `radius` instead of the turn-rate clusters.
  float radius_cm = 0;        // this curve alone
  bool radius_cm_valid = false;
  float radius_weight = 0;    // signal strength of this curve's estimate
  float rate_steady_dps = 0;  // |yaw rate| of the steady part (RadiusEstimator)
  float speed_accel_cms = 0;  // speed from centripetal accel, 0 = none (reads high)
  int64_t center_us = 0;      // |rate|-weighted centre in time (RadiusEstimator)
  // Weighted mean over recent valid curves with a similar turn rate (same
  // radius at the same speed); this is what decides `radius`.
  float radius_cm_mean = 0;
  int radius_cm_n = 0;
  int64_t t_start_us = 0;
};

class Segmenter {
 public:
  struct Params {
    // Hysteresis on the smoothed yaw rate. R40 at the slowest useful train
    // speed (~0.1 m/s on a 0.32 m radius) is ~18 deg/s, so 12 catches it.
    float curve_enter_dps = 12.0f;
    float curve_exit_dps = 6.0f;
    float min_curve_s = 0.25f;      // shorter bursts are bumps, not curves
    float exit_hold_s = 0.15f;      // rate must stay low this long to end a curve
    // A short straight between two curves often never gets below exit_dps
    // (the car body is still turning out of one curve while entering the
    // next): a confirmed curve also ends when the rate drops below this
    // fraction of its own mean rate (R40 at 0.8 m/s: 140 deg/s -> 28).
    float dip_frac = 0.2f;
    // A single straight piece between two curves the same way is shorter than
    // the car, so the rate only dips (to ~20 % of the curve's peak) instead of
    // going quiet. Below valley_frac x peak and back above valley_rise x peak
    // splits the curve at the lowest point.
    float valley_frac = 0.3f;
    float valley_rise = 0.6f;
    float min_angle_deg = 10.0f;    // less than half a piece = noise
    float min_straight_s = 0.2f;    // shorter straights are not reported
    int kink_max_pieces = 1;
    // R40 vs R56: rates differ by 1.4x at equal speed; call two clusters when
    // the fastest/slowest curve in the window differ by more than this.
    float radius_split_ratio = 1.2f;
    int radius_window_n = 8;
    float radius_window_s = 40.0f;  // older curves may have been at another speed
  };

  Segmenter() = default;
  explicit Segmenter(const Params& p) : p_(p) {}

  void set_params(const Params& p) { p_ = p; }
  const Params& params() const { return p_; }
  void reset();

  // Feed the smoothed yaw rate. Completed segments become available via pop().
  void update(int64_t t_us, float yaw_rate_dps);
  bool pop(Segment& out);

  SegType state() const { return state_; }
  // Live values of the curve in progress (valid when state() != STRAIGHT).
  float live_angle_deg() const { return angle_ + hold_angle_; }
  float live_duration_s() const { return (last_t_ - start_t_) * 1e-6f; }
  Radius live_radius(bool* certain = nullptr) const;
  // Counts curves split at a valley; the curve state stays the same across one.
  uint32_t splits() const { return splits_; }

 private:
  struct Rate { int64_t t_us; float rate; };
  Radius classify(float rate, bool* certain) const;
  void end_curve(int64_t t_end);
  void emit_straight(int64_t t_end);

  Params p_;
  SegType state_ = SegType::STRAIGHT;
  bool confirmed_ = false;     // current curve passed min duration
  bool have_t_ = false;
  int64_t last_t_ = 0;
  int64_t straight_t0_ = 0;    // start of the current straight
  int64_t start_t_ = 0;        // start of the current curve
  float angle_ = 0, hold_angle_ = 0;
  float ramp_angle_ = 0;       // angle accumulated while rising toward enter
  int64_t ramp_t0_ = 0;
  int64_t below_since_ = 0;
  bool below_ = false;
  float peak_ = 0;             // highest |rate| of the current curve
  bool in_valley_ = false;
  float vmin_ = 0, vmin_angle_ = 0;
  int64_t vmin_t_ = 0;
  uint32_t splits_ = 0;
  bool valley_pending_ = false;  // the next curve emitted was split off at a valley
  std::deque<Rate> recent_;
  std::deque<Segment> out_;
};

}  // namespace tracking
