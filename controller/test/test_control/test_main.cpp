#include <unity.h>

#include <cmath>
#include <cstring>
#include <vector>

#include "hub_link.h"
#include "knob.h"
#include "panel.h"
#include "port.h"

using namespace control;

void setUp() {}
void tearDown() {}

// ---------------- Port (speed mapping) ----------------

void test_motor_maps_onto_min_max() {
  Port p;
  std::vector<int> sent;
  p.send = [&](int8_t v) { sent.push_back(v); };
  p.configure(false, 50, 70);
  p.control(1);
  TEST_ASSERT_EQUAL(50, sent.back());
  p.control(100);
  TEST_ASSERT_EQUAL(70, sent.back());
  p.control(-100);
  TEST_ASSERT_EQUAL(-70, sent.back());
  p.control(0);
  TEST_ASSERT_EQUAL(0, sent.back());
  TEST_ASSERT_EQUAL(0, p.state());
  p.control(60);
  TEST_ASSERT_EQUAL(60, p.state());  // the power % itself
  TEST_ASSERT_EQUAL(60, sent.back());
  p.control(20);  // below min: held at min
  TEST_ASSERT_EQUAL(50, p.state());
  TEST_ASSERT_EQUAL(50, sent.back());
  p.brake();
  TEST_ASSERT_EQUAL(Port::kBrake, sent.back());
  TEST_ASSERT_EQUAL(0, p.state());
}

void test_motor_battery_scaling_and_refresh() {
  Port p;
  std::vector<int> sent;
  int full = 9000, now_mv = 9000;
  p.send = [&](int8_t v) { sent.push_back(v); };
  p.scaled = [&](uint8_t pct) { return int32_t(std::min(100L, std::lround(pct * float(full) / now_mv))); };
  p.configure(false, 10, 70);
  p.control(100);
  TEST_ASSERT_EQUAL(70, sent.back());
  now_mv = 7000;  // drained: more PWM for the same voltage
  p.refresh();
  TEST_ASSERT_EQUAL(90, sent.back());
  const size_t n = sent.size();
  p.refresh();  // unchanged: nothing sent
  TEST_ASSERT_EQUAL(n, sent.size());
  // the power map reported to the coordinator (HubState power_lo/hi)
  TEST_ASSERT_EQUAL(13, p.power_lo());
  TEST_ASSERT_EQUAL(90, p.power_hi());
  TEST_ASSERT_EQUAL(70, p.state());  // the setting, before scaling
}

void test_light_on_while_moving_and_override() {
  Port p;
  int last = -1;
  p.send = [&](int8_t v) { last = v; };
  p.configure(true, 10, 100);
  p.control(30);
  TEST_ASSERT_EQUAL(100, last);
  TEST_ASSERT_EQUAL(100, p.state());
  p.control(0);
  TEST_ASSERT_EQUAL(0, last);
  p.set_light_override(40);
  TEST_ASSERT_EQUAL(40, last);
  p.control(50);
  TEST_ASSERT_EQUAL(40, last);  // the override survives motion
  p.set_light_override(-1);
  TEST_ASSERT_EQUAL(100, last);
  p.brake();
  TEST_ASSERT_EQUAL(0, last);  // a light just goes like 0
}

void test_preview_and_limits() {
  Port p;
  int last = 0;
  p.send = [&](int8_t v) { last = v; };
  p.configure(false, 10, 70);
  p.control(-20);
  TEST_ASSERT_TRUE(p.set_power_limits(15, 70));
  p.preview_power(15);
  TEST_ASSERT_EQUAL(-15, last);  // the request's direction
  p.end_preview();
  TEST_ASSERT_EQUAL(-20, last);  // back to the request (within 15..70)
  TEST_ASSERT_FALSE(p.set_power_limits(15, 70));
  p.control(0);
  p.preview_power(70);
  TEST_ASSERT_EQUAL(70, last);  // forward when stopped
  p.end_preview();
  TEST_ASSERT_EQUAL(Port::kBrake, last);
  TEST_ASSERT_EQUAL(10, p.default_min());
}

// ---------------- Knob ----------------

void test_knob_absolute_with_dead_zone() {
  Knob k(5);
  int v = 0;
  TEST_ASSERT_FALSE(k.turn(1, &v));  // +1, +2: dead zone
  TEST_ASSERT_FALSE(k.turn(1, &v));
  TEST_ASSERT_TRUE(k.turn(1, &v));
  TEST_ASSERT_EQUAL(5, v);
  for (int i = 0; i < 40; i++) k.turn(1, &v);
  TEST_ASSERT_EQUAL(100, k.last());
  // winding past 100 does not move the zero: 20 back down is 0 again... after
  // the 19 steps 95..5 and the dead zone
  for (int i = 0; i < 20; i++) k.turn(-1, &v);
  TEST_ASSERT_EQUAL(0, k.last());
  k.sync(50);  // this position now means 50
  TEST_ASSERT_TRUE(k.turn(1, &v));
  TEST_ASSERT_EQUAL(55, v);
}

// ---------------- Panel ----------------

struct Rig {
  Panel p;
  std::vector<int> pw[6][2];
  uint32_t t = 1000;
  Rig() {
    for (int h = 1; h <= 5; h++) {
      p.hub(h).a.configure(false, 10, 70);
      p.hub(h).b.configure(true, 10, 100);
      p.hub(h).a.send = [this, h](int8_t v) { pw[h][0].push_back(v); };
      p.hub(h).b.send = [this, h](int8_t v) { pw[h][1].push_back(v); };
    }
    p.boot(t);
  }
  void run(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i += 10) {
      t += 10;
      p.tick(t);
    }
  }
  void connect(int h) {
    p.set_connected(h, true);
    run(600);
  }
  void press(int k, uint32_t ms) {
    p.knob_button(k, true, t);
    run(ms);
    p.knob_button(k, false, t);
  }
  void turn(int k, int n) {
    for (int i = 0; i < (n < 0 ? -n : n); i++) p.knob_turn(k, n < 0 ? -1 : 1, t);
  }
  int last(int h, int port = 0) { return pw[h][port].empty() ? -999 : pw[h][port].back(); }
};

void test_knob_steps_over_min_max() {
  Rig r;
  r.p.hub(1).a.configure(false, 50, 70);  // Duplo: needs 50 % to move
  r.connect(1);
  r.turn(1, 2);
  TEST_ASSERT_EQUAL(0, r.p.hub(1).a.state());  // dead zone
  r.turn(1, 1);
  TEST_ASSERT_EQUAL(50, r.p.hub(1).a.state());  // first step: min
  TEST_ASSERT_EQUAL(50, r.last(1));
  r.turn(1, 10);
  TEST_ASSERT_EQUAL(70, r.p.hub(1).a.state());  // up to max, no further
  r.turn(1, -1);
  TEST_ASSERT_EQUAL(65, r.p.hub(1).a.state());  // the zero did not move
  r.turn(1, -3);
  TEST_ASSERT_EQUAL(50, r.p.hub(1).a.state());
  r.turn(1, -1);
  TEST_ASSERT_EQUAL(0, r.p.hub(1).a.state());
  r.turn(1, -5);
  TEST_ASSERT_EQUAL(-50, r.p.hub(1).a.state());  // backwards the same
  // min raised while running: the speed is held within, the knob goes on from there
  r.turn(1, 6);  // back to +50
  r.turn(1, 1);  // 55
  TEST_ASSERT_EQUAL(55, r.p.hub(1).a.state());
  trainlink::Limits l;
  l.hub = 1;
  l.min_power = 60;
  l.max_power = 70;
  r.p.limits_cmd(l);
  TEST_ASSERT_EQUAL(60, r.p.hub(1).a.state());
  r.turn(1, 1);
  TEST_ASSERT_EQUAL(65, r.p.hub(1).a.state());
}

void test_knob_drives_its_hub_and_click_brakes() {
  Rig r;
  r.connect(2);
  r.turn(2, 3);  // 2 dead, then min power
  TEST_ASSERT_EQUAL(10, r.p.hub(2).a.state());
  TEST_ASSERT_EQUAL(100, r.last(2, 1));  // headlight on
  r.press(2, 100);  // click
  TEST_ASSERT_EQUAL(Port::kBrake, r.last(2));
  TEST_ASSERT_EQUAL(0, r.p.hub(2).a.state());
  r.press(2, 600);  // too long for a click, too short for a long press
  TEST_ASSERT_EQUAL(0, r.p.hub(2).a.state());
}

void test_hub5_replaces_hub1_on_knob1() {
  Rig r;
  r.connect(5);
  r.turn(1, 3);
  TEST_ASSERT_EQUAL(10, r.p.hub(5).a.state());
  TEST_ASSERT_EQUAL(0, r.p.hub(1).a.state());
}

void test_long_presses_couple_and_stop_all() {
  Rig r;
  r.connect(2);
  r.connect(3);
  r.turn(2, 5);  // 10, 15, 20
  r.p.knob_button(1, true, r.t);
  r.run(3100);
  TEST_ASSERT_TRUE(r.p.coupled());
  r.p.knob_button(1, false, r.t);
  TEST_ASSERT_EQUAL(20, r.p.hub(3).a.state());  // coupling syncs every hub
  r.turn(3, 1);  // coupled: any knob drives all
  TEST_ASSERT_EQUAL(25, r.p.hub(2).a.state());
  TEST_ASSERT_EQUAL(25, r.p.hub(3).a.state());
  r.p.knob_button(2, true, r.t);
  r.run(3100);  // knob 2 long: stop all
  r.p.knob_button(2, false, r.t);
  TEST_ASSERT_EQUAL(0, r.p.hub(2).a.state());
  TEST_ASSERT_EQUAL(Port::kBrake, r.last(3));
}

void test_knob_4_held_starts_ota() {
  Rig r;
  r.connect(4);
  r.turn(4, 5);  // 20
  int ota = 0;
  r.p.ota = [&] { ota++; };
  r.p.knob_button(4, true, r.t);
  r.run(2900);
  TEST_ASSERT_EQUAL(0, ota);
  r.run(200);
  TEST_ASSERT_EQUAL(1, ota);
  r.run(3000);
  TEST_ASSERT_EQUAL(1, ota);  // once per hold
  r.p.knob_button(4, false, r.t);
  r.run(100);
  TEST_ASSERT_EQUAL(20, r.p.hub(4).a.state());  // no click: the train runs on
  // held and turned (min/max adjust): no OTA
  r.p.knob_button(4, true, r.t);
  r.turn(4, 1);
  r.run(3100);
  r.p.knob_button(4, false, r.t);
  TEST_ASSERT_EQUAL(1, ota);
}

void test_held_knob_adjusts_min_max_with_preview() {
  Rig r;
  int saved = 0;
  r.p.save_limits = [&](int, int) { saved++; };
  r.connect(2);
  r.p.knob_button(2, true, r.t);  // hold knob 2
  r.p.knob_turn(2, 1, r.t);       // knob 2 = min power +5
  TEST_ASSERT_EQUAL(15, r.p.hub(2).a.min_power());
  TEST_ASSERT_EQUAL(15, r.last(2));  // previewing at the new min
  r.p.knob_turn(3, -1, r.t);         // knob 3 = max power -5
  TEST_ASSERT_EQUAL(65, r.p.hub(2).a.max_power());
  TEST_ASSERT_EQUAL(2, saved);
  r.run(100);
  r.p.knob_button(2, false, r.t);  // release: no click (it was turned), preview ends
  TEST_ASSERT_EQUAL(Port::kBrake, r.last(2));
  TEST_ASSERT_EQUAL(0, r.p.hub(2).a.state());
  r.p.knob_button(2, true, r.t);
  r.p.knob_turn(1, 1, r.t);  // knob 1 = headlight +10 on the held train
  TEST_ASSERT_EQUAL(10, r.last(2, 1));
  r.p.knob_button(2, false, r.t);
}

void test_coordinator_auto_takeover_and_timeout() {
  Rig r;
  r.connect(2);
  trainlink::Speed s;
  s.hub = 2;
  s.mode = trainlink::AUTO;
  s.target = 40;
  r.p.speed_cmd(s, r.t);
  TEST_ASSERT_TRUE(r.p.hub(2).autod);
  TEST_ASSERT_EQUAL(40, r.p.hub(2).a.state());
  // keeps driving while packets come
  for (int i = 0; i < 20; i++) {
    r.run(200);
    r.p.speed_cmd(s, r.t);
  }
  TEST_ASSERT_EQUAL(40, r.p.hub(2).a.state());
  // a cap limits it
  s.cap = 25;
  r.p.speed_cmd(s, r.t);
  TEST_ASSERT_EQUAL(25, r.p.hub(2).a.state());
  s.cap = 100;
  r.p.speed_cmd(s, r.t);
  // a knob turn takes over, continuing from 40
  r.turn(2, 1);
  TEST_ASSERT_FALSE(r.p.hub(2).autod);
  TEST_ASSERT_TRUE(r.p.hub(2).took_over);
  TEST_ASSERT_EQUAL(45, r.p.hub(2).a.state());
  r.p.speed_cmd(s, r.t);  // still AUTO from the coordinator: ignored
  TEST_ASSERT_FALSE(r.p.hub(2).autod);
  TEST_ASSERT_EQUAL(45, r.p.hub(2).a.state());
  s.mode = trainlink::MANUAL;  // the coordinator saw it
  r.p.speed_cmd(s, r.t);
  TEST_ASSERT_FALSE(r.p.hub(2).took_over);
  s.mode = trainlink::AUTO;
  s.target = 30;
  r.p.speed_cmd(s, r.t);
  TEST_ASSERT_TRUE(r.p.hub(2).autod);
  TEST_ASSERT_EQUAL(30, r.p.hub(2).a.state());
  // silence: brake within 1.5 s
  r.run(1400);
  TEST_ASSERT_EQUAL(30, r.p.hub(2).a.state());
  r.run(200);
  TEST_ASSERT_FALSE(r.p.hub(2).autod);
  TEST_ASSERT_EQUAL(0, r.p.hub(2).a.state());
  TEST_ASSERT_EQUAL(Port::kBrake, r.last(2));
  const auto st = r.p.status(1);
  TEST_ASSERT_EQUAL(trainlink::MANUAL, st.hubs[1].mode);
  TEST_ASSERT_TRUE(st.hubs[1].connected);
}

void test_manual_from_coordinator_keeps_speed() {
  Rig r;
  r.connect(3);
  trainlink::Speed s;
  s.hub = 3;
  s.mode = trainlink::AUTO;
  s.target = 30;
  r.p.speed_cmd(s, r.t);
  s.mode = trainlink::MANUAL;
  r.p.speed_cmd(s, r.t);
  TEST_ASSERT_EQUAL(30, r.p.hub(3).a.state());
  r.turn(3, 1);  // the knob continues from 30
  TEST_ASSERT_EQUAL(35, r.p.hub(3).a.state());
}

void test_sleep_after_idle_but_not_in_auto() {
  Rig r;
  r.connect(2);
  r.run(119 * 1000);
  TEST_ASSERT_FALSE(r.p.sleep_now());
  r.run(2000);
  TEST_ASSERT_TRUE(r.p.sleep_now());

  Rig q;
  q.connect(2);
  trainlink::Speed s;
  s.hub = 2;
  s.mode = trainlink::AUTO;
  s.target = 20;
  for (int i = 0; i < 1000; i++) {  // 200 s
    q.p.speed_cmd(s, q.t);
    q.run(200);
  }
  TEST_ASSERT_FALSE(q.p.sleep_now());
}

void test_hub1_stall_stops_it() {
  Rig r;
  r.p.set_stall_check(true);
  r.connect(1);
  r.turn(1, 5);
  TEST_ASSERT_EQUAL(20, r.p.hub(1).a.state());
  r.p.hub1_speed(12, r.t);
  r.run(100);
  r.p.hub1_speed(0, r.t);  // wheels stopped while commanded to move
  r.run(500);
  TEST_ASSERT_EQUAL(20, r.p.hub(1).a.state());
  r.run(600);
  TEST_ASSERT_TRUE(r.p.stalled());
  TEST_ASSERT_EQUAL(0, r.p.hub(1).a.state());
  TEST_ASSERT_EQUAL(0, r.last(1));  // coasts (a 0 request), not a brake
}

// ---------------- HubLink (protocol state) ----------------

void test_hublink_ports_announced_before_ready() {
  // The hub sends Hub Attached I/O right after notifications are enabled,
  // which reaches HubLink before on_ready(): the voltage sensor must still
  // be set up.
  lwp3::HubLink h;
  std::vector<std::vector<uint8_t>> out;
  h.set_writer([&](const uint8_t* d, size_t n) { out.emplace_back(d, d + n); });
  h.set_battery_full_mv(9000);
  const uint8_t vatt[] = {0x0F, 0x00, 0x04, 0x3C, 0x01, 0x14, 0x00, 0, 0, 0, 0, 0, 0, 0, 0};
  h.on_notify(vatt, sizeof vatt);
  TEST_ASSERT_EQUAL(0, out.size());  // not ready: nothing written
  h.on_ready();
  int info = 0, setup = 0;
  for (auto& m : out) {
    if (m.size() > 3 && m[2] == 0x22 && m[3] == 0x3C) info++;   // port mode information request
    if (m.size() > 3 && m[2] == 0x41 && m[3] == 0x3C) setup++;  // port input format setup
  }
  TEST_ASSERT_EQUAL(2, info);
  TEST_ASSERT_EQUAL(1, setup);
  // no value yet: the setup is asked again every 2 s
  size_t n = out.size();
  h.loop(100);
  TEST_ASSERT_EQUAL(n, out.size());
  h.loop(2100);
  TEST_ASSERT_EQUAL(n + 3, out.size());
  // the scale and a value arrive: no more asking
  auto range = [&](uint8_t type, float mx) {
    uint8_t m[14] = {14, 0, 0x44, 0x3C, 0, type};
    float mn = 0;
    memcpy(m + 6, &mn, 4);
    memcpy(m + 10, &mx, 4);
    h.on_notify(m, sizeof m);
  };
  range(0x01, 3893.0f);
  range(0x03, 9600.0f);
  const int16_t raw = int16_t(8000.0f * 3893.0f / 9600.0f);
  const uint8_t val[] = {6, 0, 0x45, 0x3C, uint8_t(raw), uint8_t(raw >> 8)};
  h.on_notify(val, sizeof val);
  TEST_ASSERT_FLOAT_WITHIN(5, 8000, h.voltage_mv());
  n = out.size();
  h.loop(4200);
  h.loop(6300);
  TEST_ASSERT_EQUAL(n, out.size());
}

void test_hublink_attach_feedback_retry_voltage() {
  lwp3::HubLink h;
  std::vector<std::vector<uint8_t>> out;
  h.set_writer([&](const uint8_t* d, size_t n) { out.emplace_back(d, d + n); });
  h.set_battery_full_mv(9000);
  h.on_ready();
  TEST_ASSERT_EQUAL(1, out.size());  // battery updates enabled
  TEST_ASSERT_FALSE(h.set_motor_power(0, 50, 0));  // nothing attached yet
  const uint8_t att[] = {0x0F, 0x00, 0x04, 0x00, 0x01, 0x02, 0x00, 0, 0, 0, 0, 0, 0, 0, 0};
  h.on_notify(att, sizeof att);
  TEST_ASSERT_TRUE(h.attached(0));
  TEST_ASSERT_TRUE(h.set_motor_power(0, 50, 0));
  TEST_ASSERT_EQUAL(0x81, out.back()[2]);
  // no feedback seen yet: no retries
  size_t n = out.size();
  h.loop(1000);
  TEST_ASSERT_EQUAL(n, out.size());
  const uint8_t fb_busy[] = {0x05, 0x00, 0x82, 0x00, 0x01};  // in progress only
  h.on_notify(fb_busy, sizeof fb_busy);
  h.loop(1400);
  TEST_ASSERT_EQUAL(n + 1, out.size());  // re-sent
  const uint8_t fb_done[] = {0x05, 0x00, 0x82, 0x00, 0x0A};
  h.on_notify(fb_done, sizeof fb_done);
  n = out.size();
  h.loop(3000);
  TEST_ASSERT_EQUAL(n, out.size());  // confirmed: nothing more
  // voltage sensor on port 0x3C: scale 0..3893 raw = 0..9600 mV
  const uint8_t vatt[] = {0x0F, 0x00, 0x04, 0x3C, 0x01, 0x14, 0x00, 0, 0, 0, 0, 0, 0, 0, 0};
  h.on_notify(vatt, sizeof vatt);
  auto range = [&](uint8_t type, float mx) {
    uint8_t m[14] = {14, 0, 0x44, 0x3C, 0, type};
    float mn = 0;
    memcpy(m + 6, &mn, 4);
    memcpy(m + 10, &mx, 4);
    h.on_notify(m, sizeof m);
  };
  range(0x01, 3893.0f);
  range(0x03, 9600.0f);
  bool scaled = false;
  h.on_scale = [&] { scaled = true; };
  const int16_t raw = int16_t(7500.0f * 3893.0f / 9600.0f);  // 7.5 V
  const uint8_t val[] = {6, 0, 0x45, 0x3C, uint8_t(raw), uint8_t(raw >> 8)};
  h.on_notify(val, sizeof val);
  TEST_ASSERT_TRUE(scaled);
  TEST_ASSERT_EQUAL(84, h.scaled_power(70));  // 70 % of 9 V at 7.5 V
  std::vector<int> det;
  h.on_port = [&](uint8_t p, bool a) {
    if (!a) det.push_back(p);
  };
  h.on_disconnected();
  TEST_ASSERT_EQUAL(1, det.size());
  TEST_ASSERT_EQUAL(70, h.scaled_power(70));
}

// POWER: the coordinator's power goes out as is (no map, no battery scaling);
// a knob turn continues from the request it stands for; MANUAL goes back to
// the knob's map.
void test_power_mode_from_coordinator() {
  Rig r;
  r.connect(2);
  int now_mv = 7000;  // drained: the map alone would raise the power
  r.p.hub(2).a.scaled = [&](uint8_t pct) { return int32_t(std::min(100L, std::lround(pct * 9000.0f / now_mv))); };
  trainlink::Speed s;
  s.hub = 2;
  s.mode = trainlink::POWER;
  s.target = 37;
  r.p.speed_cmd(s, r.t);
  TEST_ASSERT_EQUAL(37, r.last(2));
  TEST_ASSERT_EQUAL(100, r.last(2, 1));  // the headlight follows
  r.p.hub(2).a.refresh();  // battery scaling does not touch it
  TEST_ASSERT_EQUAL(37, r.last(2));
  auto st = r.p.status(1);
  TEST_ASSERT_EQUAL(trainlink::POWER, st.hubs[1].mode);
  TEST_ASSERT_EQUAL(37, st.hubs[1].power);
  TEST_ASSERT_EQUAL(10, st.hubs[1].min_power);
  TEST_ASSERT_EQUAL(70, st.hubs[1].max_power);
  // the setting 37 % power stands for at 7 V (battery scaling undone)
  const int req = r.p.hub(2).a.state();
  TEST_ASSERT_EQUAL(29, req);
  r.turn(2, 1);  // the knob takes over, one step on
  TEST_ASSERT_FALSE(r.p.hub(2).autod);
  const int now_req = r.p.hub(2).a.state();  // on, to the knob's next 5 % step
  TEST_ASSERT_EQUAL(35, now_req);
  TEST_ASSERT_EQUAL(45, r.last(2));  // 35 % of 9 V at 7 V
  // POWER 0 stops (coasting, as a 0 request)
  Rig q;
  q.connect(3);
  s.hub = 3;
  s.target = 40;
  q.p.speed_cmd(s, q.t);
  s.target = 0;
  q.p.speed_cmd(s, q.t);
  TEST_ASSERT_EQUAL(0, q.last(3));
  TEST_ASSERT_EQUAL(0, q.p.hub(3).a.state());
  // silence brakes, as in AUTO
  s.target = 40;
  q.p.speed_cmd(s, q.t);
  q.run(1600);
  TEST_ASSERT_EQUAL(Port::kBrake, q.last(3));
}

void test_limits_from_coordinator() {
  Rig r;
  int saved = 0;
  r.p.save_limits = [&](int h, int port) { saved = h * 10 + port; };
  r.connect(4);
  trainlink::Limits l;
  l.hub = 4;
  l.min_power = 20;
  l.max_power = 80;
  r.p.limits_cmd(l);
  TEST_ASSERT_EQUAL(40, saved);
  TEST_ASSERT_EQUAL(20, r.p.hub(4).a.min_power());
  TEST_ASSERT_EQUAL(80, r.p.hub(4).a.max_power());
  TEST_ASSERT_EQUAL(80, r.p.status(1).hubs[3].max_power);
  saved = 0;
  r.p.limits_cmd(l);  // unchanged: not saved again
  TEST_ASSERT_EQUAL(0, saved);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_motor_maps_onto_min_max);
  RUN_TEST(test_motor_battery_scaling_and_refresh);
  RUN_TEST(test_light_on_while_moving_and_override);
  RUN_TEST(test_preview_and_limits);
  RUN_TEST(test_knob_absolute_with_dead_zone);
  RUN_TEST(test_knob_drives_its_hub_and_click_brakes);
  RUN_TEST(test_knob_steps_over_min_max);
  RUN_TEST(test_hub5_replaces_hub1_on_knob1);
  RUN_TEST(test_long_presses_couple_and_stop_all);
  RUN_TEST(test_knob_4_held_starts_ota);
  RUN_TEST(test_held_knob_adjusts_min_max_with_preview);
  RUN_TEST(test_coordinator_auto_takeover_and_timeout);
  RUN_TEST(test_manual_from_coordinator_keeps_speed);
  RUN_TEST(test_sleep_after_idle_but_not_in_auto);
  RUN_TEST(test_hub1_stall_stops_it);
  RUN_TEST(test_hublink_attach_feedback_retry_voltage);
  RUN_TEST(test_hublink_ports_announced_before_ready);
  RUN_TEST(test_power_mode_from_coordinator);
  RUN_TEST(test_limits_from_coordinator);
  return UNITY_END();
}
