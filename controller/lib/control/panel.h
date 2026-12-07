#pragma once
#include <cstdint>
#include <functional>

#include "knob.h"
#include "port.h"
#include "trainlink.h"

namespace control {

// The knob controller's behaviour, without hardware (from the ESPHome
// controls.yaml / knob-package.yaml / hub1-stall.yaml): 4 knobs, the Couple and
// Stop All buttons, the status LEDs, the inactivity timer and the
// coordinator's speed commands. The firmware feeds it events with a
// millisecond clock and reads LEDs and "sleep now" back.
//
// Hubs 1..5; knob k drives hub k, knob 1 drives hub 5 instead while only hub 5
// is connected (hub 1 / hub 5 are alternatives).
class Panel {
 public:
  static constexpr int kHubs = 5;
  static constexpr int kKnobs = 4;
  static constexpr int kStep = 5;               // % per detent (and min/max adjust)
  static constexpr uint32_t kLongMs = 3000;     // long press
  static constexpr uint32_t kClickMinMs = 50;   // a click is 50..350 ms
  static constexpr uint32_t kClickMaxMs = 350;
  static constexpr uint32_t kButtonFilterMs = 30;  // Couple / Stop All debounce
  static constexpr int kIdleStoppedS = 120;     // sleep after 2 min with every motor at 0
  static constexpr int kIdleRunningS = 600;     // 10 min while any runs
  static constexpr int kWarnS = 30;             // last 30 s: the status LED blinks
  static constexpr uint32_t kSleepDelayMs = 500;  // after stop_all, before sleeping
  static constexpr int kHubBatteryLowPct = 20;

  struct Hub {
    Port a, b;  // a = motor, b = light (or a second motor)
    bool connected = false;
    int battery_pct = -1;
    // coordinator
    bool autod = false;       // AUTO/POWER: the coordinator drives
    bool power_mode = false;  // ... with motor power % (target), not a request
    bool took_over = false;   // was AUTO, a knob/stop made it manual (until the coordinator says MANUAL)
    int target = 0;
    int cap = 100;
    uint32_t last_rx = 0;
    int req = 0;              // the manual request (knob / coupled), before the cap
  };

  Panel();
  Hub& hub(int h) { return hubs_[h - 1]; }
  const Hub& hub(int h) const { return hubs_[h - 1]; }
  // Hub 1 has the Duplo speedometer: stall reset.
  void set_stall_check(bool on) { stall_on_ = on; }
  void set_battery_low_v(float v) { battery_low_v_ = v; }

  // min/max of a motor port changed by hand: save them (hub, port 0/1).
  std::function<void(int hub, int port)> save_limits;
  std::function<void(const char*)> log;
  // Knob 3 + Knob 4 buttons held together for kLongMs: OTA mode.
  std::function<void()> ota;

  // ---- inputs ----
  void boot(uint32_t now);
  void set_connected(int h, bool c) { hub(h).connected = c; }
  void knob_turn(int k, int dir, uint32_t now);
  void knob_button(int k, bool down, uint32_t now);
  void couple_button(bool down, uint32_t now);
  void stop_button(bool down, uint32_t now);
  void speed_cmd(const trainlink::Speed& s, uint32_t now);
  // The coordinator sets a motor's min/max (saved via save_limits).
  void limits_cmd(const trainlink::Limits& l);
  void hub1_speed(int16_t v, uint32_t now);
  void set_battery_v(float v) { battery_v_ = v; }
  void keep_awake() { keep_awake_ = true; }  // this tick (OTA, ...)
  void tick(uint32_t now);

  // ---- outputs ----
  bool led_green() const { return green_; }
  bool led_red() const { return red_; }
  bool led_hub(int i) const { return hub_led_[i]; }  // 0..3
  bool sleep_now() const { return sleep_now_; }
  bool coupled() const { return coupled_; }
  bool stalled() const { return stalled_; }
  bool any_auto() const;
  trainlink::HubStatus status(uint16_t seq) const;  // battery_mv left 0

  // ---- actions (also used by the firmware) ----
  void stop_all();
  void toggle_coupled();

 private:
  struct Button {
    bool down = false;       // filtered
    bool raw = false;
    uint32_t raw_t = 0, down_t = 0;
    bool long_fired = false;
  };
  // Filtered press/release edges; returns +1 press, -1 release, 0 nothing.
  int filter(Button& b, bool raw, uint32_t now, uint32_t filter_ms);
  int active_hub(int k) const;  // 1..5
  int alt_hub(int k) const { return k == 1 ? 5 : k; }
  void apply(int h, int v);       // both ports, with the cap
  void apply_power(int h, int p); // POWER: motor power as is, the light follows
  void drive(int h, int v);       // a manual request (takes AUTO over)
  void take_over(int h);
  void brake_hub(int h);
  void apply_all(int v);
  void sync_knobs_of(int h, int speed);
  void adjust_held(int train, int knob, int dir);
  void knob_click(int k);
  void restart_idle(uint32_t now);
  void second(uint32_t now);
  bool running() const;

  Hub hubs_[kHubs];
  Knob knobs_[kKnobs];
  Button kb_[kKnobs], couple_, stop_;
  bool rotated_held_[kKnobs] = {};
  int held_knob_ = 0;  // 1..4, 0 none
  bool ota_fired_ = false;
  bool coupled_ = false;
  int ref_speed_ = 0;
  // inactivity
  int idle_s_ = 0, idle_limit_ = kIdleRunningS;
  bool was_running_ = true, warning_ = false, keep_awake_ = false;
  uint32_t next_s_ = 0, sleep_at_ = 0;
  bool going_ = false, sleep_now_ = false;
  // LEDs
  uint32_t next_500_ = 0, next_250_ = 0, t500_ = 0, t250_ = 0;
  bool was_conn_[kHubs] = {};
  bool green_ = false, red_ = false, hub_led_[4] = {};
  float battery_v_ = -1, battery_low_v_ = 4.4f;
  // stall (hub 1)
  bool stall_on_ = false, was_moving_ = false, stalled_ = false;
  int16_t last_speed_ = 0;
  uint32_t stall_at_ = 0;
};

}  // namespace control
