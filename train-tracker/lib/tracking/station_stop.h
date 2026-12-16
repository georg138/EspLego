#pragma once
#include <cstdint>

namespace tracking {

// AUTO driving towards a stop (a station, a switch): cruise; nearing it, ramp
// the speed down to a crawl, then 0 when the remaining distance is what the
// train coasts from the crawl; wait, go on. The coasting distance is learned
// from where the train actually stood (stop error = remaining distance at
// standstill, + short, - overshot). Pure: fed the signed distance to the stop
// (or nothing when the locator is not sure), returns the target speed (%).
// Which stop, and not stopping at the same one again, is StopProgram's job.
class StationStop {
 public:
  struct Params {
    float ramp_cm = 60.0f;   // from cruise down to crawl over this distance
    int crawl_pct = 15;      // the last stretch (above the motor's minimum)
    float coast_cm = 8.0f;   // first guess: coasting from the crawl to a stop
    float coast_s = 0.6f;    // ... with the speed known: it coasts speed x this
    float learn = 0.5f;      // share of a stop error taken into coast_cm
    float wait_s = 10.0f;
    float lost_s = 2.0f;     // unsure this long while approaching: cruise on
  };
  enum State : uint8_t { CRUISE, APPROACH, STOPPING, WAIT };

  void set_params(const Params& p) { p_ = p; coast_ = p.coast_cm; tau_ = p.coast_s; }
  void reset();
  void set_wait(float s) { p_.wait_s = s; }
  void set_crawl(int pct) { p_.crawl_pct = pct; }
  void release();  // on from wherever it is, without counting a stop done
  // have_dist: the locator is sure and the station is on the track near it.
  // speed_cms: the train's speed now (0: not known): how far it coasts goes by it, so also the
  // first stop and one from a high speed (still above the crawl) end where they should.
  int update(float dt, bool have_dist, float dist_cm, bool stationary, int cruise,
             float speed_cms = 0);
  // How far before a stop it has to know of it, driving at this speed.
  float needs_cm(float speed_cms) const {
    return p_.ramp_cm + (speed_cms > 0 ? tau_ * speed_cms : coast_);
  }

  State state() const { return st_; }
  float coast_cm() const { return coast_; }
  float last_error_cm() const { return err_; }  // NAN before the first stop
  int stops() const { return stops_; }
  // A stop finished (waited, or given up while unsure): counts up.
  int done() const { return done_; }
  float wait_left_s() const { return st_ == WAIT ? p_.wait_s - t_ : 0; }

 private:
  Params p_;
  State st_ = CRUISE;
  float t_ = 0;  // time in the state
  float coast_ = 8.0f;
  float tau_ = 0.6f, cmd_v_ = 0;  // coasting time, speed when 0 was commanded
  float cmd_d_ = 0;  // distance left when 0 was commanded
  float err_ = 0.0f / 0.0f;
  int stops_ = 0;
  int done_ = 0;
  float still_ = 0;
};

}  // namespace tracking
