#pragma once
#include <string>

namespace tracking {

// The train's speed (cm/s, in curves) from the drive level the hub runs at:
// the voltage at the motor as % of 9 V (Pipeline::set_drive; the bare
// setting % when the controller doesn't say): v = k * x + c, learned from curves
// driven at a steady setting (their speed: steady turn rate x radius). A
// weighted least-squares fit with forgetting follows a draining battery; with
// all settings seen close together only the proportional part (c = 0).
// step() follows the setting with a first-order lag (the train speeds up and
// brakes over a while).
class SpeedModel {
 public:
  struct Params {
    float forget = 0.9f;    // weight kept per new sample
    float min_spread = 15;  // % between settings for a slope + offset
    int min_samples = 3;
    float tau_s = 0.6f;     // lag of the speed behind the setting
  };

  void set_params(const Params& p) { p_ = p; }
  void reset();
  void learn(float pct, float v_cms);
  bool ready() const { return n_ >= p_.min_samples; }
  float predict(float pct) const;
  float k() const { return k_; }
  float c() const { return c_; }
  int samples() const { return n_; }

  // The setting now (dt since the last call): the lagged speed.
  void step(float dt, float pct);
  float speed_now() const { return predict(lag_pct_); }
  float lagged_pct() const { return lag_pct_; }

  std::string save() const;
  bool load(const std::string& s);

 private:
  void fit();
  Params p_;
  // weighted sums
  double w_ = 0, sp_ = 0, sv_ = 0, spp_ = 0, spv_ = 0;
  float pmin_ = 0, pmax_ = 0;  // settings seen (recent)
  int n_ = 0;
  float k_ = 0, c_ = 0;
  float lag_pct_ = 0;
};

}  // namespace tracking
