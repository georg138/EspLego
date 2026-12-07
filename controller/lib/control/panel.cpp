#include "panel.h"

#include <algorithm>
#include <cstdlib>

namespace control {
namespace {
int clamp100(int v) { return std::max(0, std::min(100, v)); }
int capped(int v, int cap) { return v < 0 ? -std::min(-v, cap) : std::min(v, cap); }
}  // namespace

Panel::Panel() {
  for (auto& k : knobs_) k = Knob(kStep);
}

void Panel::boot(uint32_t now) {
  next_500_ = next_250_ = now;
  restart_idle(now);
}

int Panel::active_hub(int k) const {
  if (k == 1 && hub(5).connected && !hub(1).connected) return 5;
  return k;
}

bool Panel::any_auto() const {
  for (const Hub& h : hubs_)
    if (h.autod) return true;
  return false;
}

bool Panel::running() const {
  for (const Hub& h : hubs_)
    if (h.a.state() != 0 || h.b.state() != 0) return true;
  return false;
}

// ---- speed paths ----

void Panel::apply(int h, int v) {
  Hub& x = hub(h);
  const int e = capped(v, x.cap);
  x.a.control(e);
  x.b.control(e);
}

void Panel::apply_power(int h, int p) {
  Hub& x = hub(h);
  x.a.control_power(p);
  x.b.control(x.a.state());
}

void Panel::take_over(int h) {
  Hub& x = hub(h);
  if (!x.autod) return;
  x.autod = false;
  x.took_over = true;
  x.req = x.a.state();
  if (log) log("knob took over from the coordinator");
}

void Panel::drive(int h, int v) {
  take_over(h);
  hub(h).req = v;
  apply(h, v);
}

void Panel::brake_hub(int h) {
  Hub& x = hub(h);
  take_over(h);
  x.req = 0;
  x.a.brake();
  x.b.brake();
}

void Panel::apply_all(int v) {
  for (int h = 1; h <= kHubs; h++)
    if (hub(h).connected) drive(h, v);
}

void Panel::sync_knobs_of(int h, int speed) {
  for (int k = 1; k <= kKnobs; k++)
    if (active_hub(k) == h) knobs_[k - 1].sync(speed);
}

void Panel::stop_all() {
  for (int h = 1; h <= kHubs; h++) {
    brake_hub(h);
    hub(h).b.set_light_override(-1);
  }
  ref_speed_ = 0;
  for (Knob& k : knobs_) k.sync(0);
}

void Panel::toggle_coupled() {
  coupled_ = !coupled_;
  // Every knob's current position now means the shared speed.
  for (Knob& k : knobs_) k.sync(ref_speed_);
  if (coupled_) apply_all(ref_speed_);
}

// ---- knobs and buttons ----

void Panel::knob_turn(int k, int dir, uint32_t now) {
  if (k < 1 || k > kKnobs) return;
  if (held_knob_ != 0) {
    adjust_held(held_knob_, k, dir);
  } else {
    const int h = active_hub(k);
    // The coordinator drove this hub: the knob continues from its speed.
    if (!coupled_ && hub(h).autod) knobs_[k - 1].sync(hub(h).a.state());
    int v;
    if (knobs_[k - 1].turn(dir, &v)) {
      ref_speed_ = v;
      if (coupled_) apply_all(v);
      else drive(h, v);
    }
  }
  restart_idle(now);
}

void Panel::adjust_held(int train, int knob, int dir) {
  const int h = active_hub(train);
  rotated_held_[train - 1] = true;  // that press is no longer a click
  Port* ports[2] = {&hub(h).a, &hub(h).b};
  for (int i = 0; i < 2; i++) {
    Port& p = *ports[i];
    if (p.is_light()) {
      if (knob == 1) p.set_light_override(clamp100(p.state() + dir * 10));
    } else if (knob == 2) {
      if (p.set_power_limits(std::min<int>(p.max_power(), clamp100(p.min_power() + dir * kStep)),
                             p.max_power()) &&
          save_limits)
        save_limits(h, i);
      p.preview_power(p.min_power());
    } else if (knob == 3) {
      if (p.set_power_limits(p.min_power(),
                             std::max<int>(p.min_power(), clamp100(p.max_power() + dir * kStep))) &&
          save_limits)
        save_limits(h, i);
      p.preview_power(p.max_power());
    }
  }
}

int Panel::filter(Button& b, bool raw, uint32_t now, uint32_t filter_ms) {
  if (raw != b.raw) {
    b.raw = raw;
    b.raw_t = now;
  }
  if (b.raw == b.down || now - b.raw_t < filter_ms) return 0;
  b.down = b.raw;
  if (b.down) {
    b.down_t = now;
    b.long_fired = false;
    return 1;
  }
  return -1;
}

void Panel::knob_click(int k) {
  if (coupled_) {
    stop_all();
    return;
  }
  // Brake both hubs of this knob, then the headlight back to automatic.
  const int hs[2] = {k, alt_hub(k)};
  for (int i = 0; i < (hs[0] == hs[1] ? 1 : 2); i++) {
    brake_hub(hs[i]);
    hub(hs[i]).b.set_light_override(-1);
  }
  ref_speed_ = 0;
  knobs_[k - 1].sync(0);
}

void Panel::knob_button(int k, bool down, uint32_t now) {
  if (k < 1 || k > kKnobs) return;
  Button& b = kb_[k - 1];
  const int e = filter(b, down, now, 0);
  if (e > 0) {
    rotated_held_[k - 1] = false;
    if (held_knob_ == 0) held_knob_ = k;
  } else if (e < 0) {
    if (held_knob_ == k) held_knob_ = 0;
    // End a min/max preview (no-op on ports not previewing).
    for (int h : {k, alt_hub(k)}) {
      hub(h).a.end_preview();
      hub(h).b.end_preview();
    }
    const uint32_t dur = now - b.down_t;
    if (dur >= kClickMinMs && dur <= kClickMaxMs) {
      if (!rotated_held_[k - 1]) knob_click(k);
      restart_idle(now);
    }
  }
}

void Panel::couple_button(bool down, uint32_t now) {
  if (filter(couple_, down, now, kButtonFilterMs) < 0) {
    const uint32_t dur = now - couple_.down_t;
    if (dur >= kClickMinMs && dur <= kClickMaxMs) {
      toggle_coupled();
      restart_idle(now);
    }
  }
}

void Panel::stop_button(bool down, uint32_t now) {
  if (filter(stop_, down, now, kButtonFilterMs) < 0) {
    const uint32_t dur = now - stop_.down_t;
    if (dur >= kClickMinMs && dur <= kClickMaxMs) {
      stop_all();
      restart_idle(now);
    }
  }
}

// ---- coordinator ----

void Panel::speed_cmd(const trainlink::Speed& s, uint32_t now) {
  if (s.hub < 1 || s.hub > kHubs) return;
  const int h = s.hub;
  Hub& x = hub(h);
  x.last_rx = now;
  x.cap = std::min<int>(100, s.cap);
  if (s.mode == trainlink::AUTO || s.mode == trainlink::POWER) {
    if (x.took_over) {  // the knob has it until the coordinator says MANUAL
      apply(h, x.req);  // a new cap still applies
      return;
    }
    if (!x.autod && log) log("coordinator drives");
    x.autod = true;
    x.target = s.target;
    x.power_mode = s.mode == trainlink::POWER;
    if (x.power_mode) {
      if (!x.a.raw() || x.a.last_power() != s.target) apply_power(h, s.target);
    } else if (x.a.raw() || capped(s.target, x.cap) != x.a.state()) {
      apply(h, s.target);
    }
    return;
  }
  x.took_over = false;
  if (x.autod) {  // back to the knob, at the current speed
    x.autod = false;
    x.req = x.a.state();
    if (!coupled_) sync_knobs_of(h, x.req);
  }
  if (x.a.raw() || capped(x.req, x.cap) != x.a.state()) apply(h, x.req);
}

void Panel::limits_cmd(const trainlink::Limits& l) {
  if (l.hub < 1 || l.hub > kHubs) return;
  Port& a = hub(l.hub).a;
  if (a.is_light()) return;
  if (a.set_power_limits(l.min_power, l.max_power) && save_limits) save_limits(l.hub, 0);
}

trainlink::HubStatus Panel::status(uint16_t seq) const {
  trainlink::HubStatus s;
  s.seq = seq;
  s.n = kHubs;
  for (int h = 1; h <= kHubs; h++) {
    const Hub& x = hub(h);
    trainlink::HubState& o = s.hubs[h - 1];
    o.hub = uint8_t(h);
    o.connected = x.connected;
    o.mode = !x.autod ? trainlink::MANUAL : (x.power_mode ? trainlink::POWER : trainlink::AUTO);
    o.knob_took_over = x.took_over;
    o.knob = int8_t(x.req);
    o.effective = int8_t(x.a.state());
    const int p = x.a.last_power();
    o.power = int8_t(p == Port::kBrake ? 0 : p);
    if (!x.a.is_light()) {
      o.min_power = x.a.min_power();
      o.max_power = x.a.max_power();
    }
  }
  return s;
}

// ---- stall (hub 1, Duplo speedometer) ----

void Panel::hub1_speed(int16_t v, uint32_t now) {
  if (!stall_on_) return;
  last_speed_ = v;
  if (v != 0) {
    was_moving_ = true;
    stalled_ = false;
    stall_at_ = 0;
  } else if (was_moving_) {
    was_moving_ = false;
    stall_at_ = now + 1000;
    if (stall_at_ == 0) stall_at_ = 1;
  }
}

// ---- timers ----

void Panel::restart_idle(uint32_t now) {
  warning_ = false;
  idle_s_ = 0;
  idle_limit_ = kIdleRunningS;
  was_running_ = true;
  next_s_ = now + 1000;
}

void Panel::second(uint32_t now) {
  const bool run = running();
  if (run != was_running_) {
    was_running_ = run;
    idle_s_ = 0;
  } else {
    idle_s_++;
  }
  idle_limit_ = run ? kIdleRunningS : kIdleStoppedS;
  // Never sleep while the coordinator drives a train (or OTA runs).
  if (any_auto() || keep_awake_) idle_s_ = 0;
  keep_awake_ = false;
  warning_ = idle_s_ >= idle_limit_ - kWarnS;
  if (idle_s_ >= idle_limit_) {
    // Zero every motor before sleeping: LEGO hubs keep running when the
    // BLE link drops.
    warning_ = true;
    stop_all();
    going_ = true;
    sleep_at_ = now + kSleepDelayMs;
  }
}

void Panel::tick(uint32_t now) {
  if (next_s_ == 0 && next_500_ == 0) boot(now);
  // long presses (fire while held)
  for (int k = 1; k <= kKnobs; k++) {
    Button& b = kb_[k - 1];
    if (b.down && !b.long_fired && now - b.down_t >= kLongMs) {
      b.long_fired = true;
      if (!rotated_held_[k - 1]) {
        if (k == 1) toggle_coupled();
        else if (k == 2) stop_all();
        restart_idle(now);
      }
    }
  }
  // Knob 3 + Knob 4 held together (neither turned): OTA mode
  {
    const Button &b3 = kb_[2], &b4 = kb_[3];
    if (b3.down && b4.down) {
      const uint32_t since = std::max(b3.down_t, b4.down_t);
      if (!ota_fired_ && now - since >= kLongMs && !rotated_held_[2] && !rotated_held_[3]) {
        ota_fired_ = true;
        if (log) log("knobs 3+4 held: OTA mode");
        if (ota) ota();
      }
    } else {
      ota_fired_ = false;
    }
  }
  // the coordinator went silent while driving or capping: brake
  for (int h = 1; h <= kHubs; h++) {
    Hub& x = hub(h);
    if ((x.autod || x.cap < 100) && now - x.last_rx > trainlink::kSilenceMs) {
      if (log) log("coordinator silent: brake");
      x.autod = false;
      x.took_over = false;
      x.cap = 100;
      x.req = 0;
      x.a.brake();
      x.b.brake();
      if (!coupled_) sync_knobs_of(h, 0);
    }
  }
  // stall check
  if (stall_at_ && int32_t(now - stall_at_) >= 0) {
    stall_at_ = 0;
    if (last_speed_ == 0 && hub(1).a.state() != 0) {
      stalled_ = true;
      if (log) log("hub 1 stalled");
      if (coupled_) {
        stop_all();
      } else {
        take_over(1);
        hub(1).req = 0;
        hub(1).a.control(0);
        hub(1).b.control(0);
        hub(1).b.set_light_override(-1);
        ref_speed_ = 0;
        knobs_[0].sync(0);
      }
    }
  }
  // inactivity
  if (going_) {
    if (int32_t(now - sleep_at_) >= 0) sleep_now_ = true;
  } else {
    while (int32_t(now - next_s_) >= 0 && !going_) {
      next_s_ += 1000;
      second(now);
    }
  }
  // status LED, 500 ms: blue = a hub connected, magenta = none, alternating
  // red = battery low, blinking = sleep warning
  while (int32_t(now - next_500_) >= 0) {
    next_500_ += 500;
    t500_++;
    // a hub (re)connecting re-zeroes its knob at the knob's current position
    for (int h = 1; h <= kHubs; h++) {
      const bool c = hub(h).connected;
      if (c && !was_conn_[h - 1]) {
        const int k = h == 5 ? 1 : h;
        if (k <= kKnobs) knobs_[k - 1].sync(0);
        if (hub(h).autod) {
          if (hub(h).power_mode) apply_power(h, hub(h).target);
          else apply(h, hub(h).target);
        }
      }
      was_conn_[h - 1] = c;
    }
    bool any = false;
    for (const Hub& x : hubs_) any = any || x.connected;
    const bool low = battery_v_ >= 0 && battery_v_ < battery_low_v_;
    bool g = true, r = !any;
    if (low && (t500_ % 2) == 1) {
      g = false;
      r = true;
    }
    if (warning_ && ((t500_ / 2) % 2) == 1) g = r = false;
    green_ = g;
    red_ = r;
  }
  // hub LEDs, 250 ms: on = connected, 1 Hz blink = coupled, three dips = battery low
  while (int32_t(now - next_250_) >= 0) {
    next_250_ += 250;
    t250_++;
    auto led = [&](bool c, int pct) {
      if (!c) return false;
      if (pct >= 0 && pct < kHubBatteryLowPct) {
        const uint32_t ph = t250_ % 13;
        return !(ph == 0 || ph == 2 || ph == 4);
      }
      return !coupled_ || ((t250_ / 2) % 2) == 0;
    };
    const bool use5 = hub(5).connected && !hub(1).connected;
    hub_led_[0] = led(hub(1).connected || hub(5).connected, use5 ? hub(5).battery_pct : hub(1).battery_pct);
    for (int i = 1; i < 4; i++) hub_led_[i] = led(hub(i + 1).connected, hub(i + 1).battery_pct);
  }
  if (going_) {
    green_ = red_ = false;
    for (bool& l : hub_led_) l = false;
  }
}

}  // namespace control
