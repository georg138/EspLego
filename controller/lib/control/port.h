#pragma once
#include <cstdint>
#include <functional>

namespace control {

// One hub port: a train motor or a Powered Up light (from the ESPHome
// LWP3MotorNumber). Pure: power goes out through `send`, the battery scaling
// comes in through `scaled`.
//  - Motor: a request is the motor power in % of the full-battery voltage,
//    held within min..max (sign kept, 0 stays 0), so a motor that needs a
//    minimum power never sits in a dead zone; scaled up as the battery drains.
//  - Light: on while the last request was nonzero, or a manual brightness.
class Port {
 public:
  static constexpr int8_t kBrake = 127;

  std::function<void(int8_t power)> send;
  std::function<int32_t(uint8_t pct)> scaled = [](uint8_t p) { return int32_t(p); };

  void configure(bool light, uint8_t min_power, uint8_t max_power);
  bool is_light() const { return light_; }

  // A speed request -100..100: the power % (of full battery), within min..max.
  void control(int32_t request);
  // Motor: run at this power % (-100..100) as is: no min/max map, no battery
  // scaling (the coordinator did both). state() reads back the setting that
  // power stands for (battery scaling undone), so a knob taking over
  // continues from there. Light:
  // like a request.
  void control_power(int32_t power);
  bool raw() const { return raw_; }
  // Motor: brakes hard (not coasting like 0). Light: like a 0 request.
  void brake();
  // Hub disconnected or the device detached: back to idle, nothing sent.
  void reset();
  // The battery scaling changed: re-send a running motor's power.
  void refresh();
  // Motor: run at `pct` in the request's direction without changing the
  // request, so a min/max being adjusted can be felt. end_preview() goes back.
  void preview_power(uint8_t pct);
  void end_preview();
  // Light: -1 automatic, 0..100 manual brightness.
  void set_light_override(int v);
  int light_override() const { return override_; }

  // Clamped 0..100; true if they changed (the caller saves them).
  bool set_power_limits(int min_power, int max_power);
  uint8_t min_power() const { return min_; }
  uint8_t max_power() const { return max_; }
  uint8_t default_min() const { return def_min_; }
  uint8_t default_max() const { return def_max_; }

  // What the UI/knobs read back: a motor's power % (within min..max, before
  // battery scaling), a light's brightness.
  int32_t state() const { return state_; }
  int8_t last_power() const { return last_power_; }
  // Motor: the power map now (battery scaling included), request 1 -> lo,
  // 100 -> hi (trainlink::power_for). Light: 0/0.
  int power_lo() const;
  int power_hi() const;

 private:
  int32_t effective(int32_t request) const;  // held within min..max
  int8_t mapped(int32_t request) const;
  void out(int8_t power);
  void apply_light();

  bool light_ = false;
  uint8_t min_ = 0, max_ = 100, def_min_ = 0, def_max_ = 100;
  int32_t request_ = 0;
  int32_t state_ = 0;
  int8_t last_power_ = 0;
  bool previewing_ = false;
  bool raw_ = false;  // control_power(): raw_power_ is what it runs at
  int32_t raw_power_ = 0;
  int override_ = -1;
};

}  // namespace control
