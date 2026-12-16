#include "drive.h"

#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <esp_now.h>

#include <algorithm>
#include <cmath>
#include <cstring>

#include "app.h"
#include "nodes.h"
#include "sdlog.h"

#if __has_include("secrets.h")
#define DRIVE_ENABLED 1
#else
#define DRIVE_ENABLED 0
#endif

namespace drive {
namespace {

constexpr uint32_t kLinkMs = 2000;
constexpr uint32_t kKnobShowMs = 4000;

portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
bool g_started = false;
// from the receive callback (Wi-Fi task)
uint8_t g_ctl[6] = {};
volatile bool g_have_ctl = false;
bool g_peer_added = false;
trainlink::HubStatus g_rx;
volatile uint32_t g_rx_ms = 0;
volatile bool g_rx_new = false;
// main loop
constexpr int kTrains = tracking::Fleet::kTrains;
// CAL: AUTO through these, each until the model learned 2 curves at it: motor
// powers at these shares of the hub's min..max (raw, as sent), or with an old
// controller (no min/max) these requests
constexpr float kCalShare[] = {0.1f, 0.4f, 0.7f, 1.0f};
constexpr int kCal[] = {25, 40, 55, 70};
constexpr int kCalSteps = sizeof kCal / sizeof kCal[0];
constexpr int kCalCurves = 2;
constexpr int kSlow = 30;  // no faster than this while a loop is being checked

uint16_t g_seq = 0;
uint32_t g_prog_ms = 0;
bool g_was_replay = false;

// One train's drive: its hub, AUTO, stops, CAL, speed model.
struct Train {
  int t = 0;
  trainlink::HubState hub;
  bool is_auto = false, held = false;
  int target = 0;
  tracking::StopProgram stop;
  bool cal = false;
  int cal_step = 0, cal_n0 = 0;
  // the speed model (in the pipeline), kept per hub in NVS
  int model_hub = 0, model_saved_n = 0;
  bool was_rec = false;
  bool drv_known = false;
  int drv_pct = 0;
  float drv_level = -1;  // as last recorded
  // min/max asked for: re-sent until the status shows them
  trainlink::Limits lim;
  int lim_tries = 0;
  uint32_t lim_next = 0;
  uint32_t next_send = 0;
  uint32_t knob_ms = 0;
  coord::RunCmd cmd;  // while the pair runs

  tracking::Pipeline& pipe() { return g_fleet.train(t); }
  int hub_no() const { return g_settings.hub(t); }
  // B with A's hub has none: A's commands must not be answered by B's
  bool used() const { return t == 0 || hub_no() != g_settings.hub(0); }
  bool ok() const { return linked() && used() && hub.connected && hub.hub == hub_no(); }
  // The controller reports the hub's min/max: we map and scale, and send power.
  bool mapped() const { return ok() && trainlink::has_limits(hub); }
  int cal_power_at(int step) const {
    const int lo = hub.min_power, hi = hub.max_power;
    return int(std::lround(lo + (hi - lo) * kCalShare[step]));
  }
  // The motor power AUTO runs at now (mapped() only): CAL's raw power, else
  // the request mapped onto min..max and scaled for the battery, as the
  // controller would.
  int power_now() const {
    if (cal) return cal_power_at(cal_step);
    return trainlink::power_for_request(target, hub);
  }
  void load_model();
  void save_model();
  void send();
  void send_limits();
  void set_auto(bool on);
  void set_target(int v);
  void report(uint32_t now);  // the setting the hub runs at, for the locator and the recording
  void loop(uint32_t now, float dt);
};
Train g_train[kTrains];
Train& train(int t) { return g_train[t > 0 && t < kTrains ? t : 0]; }

// both trains together
coord::RunTrains g_pair;
bool g_pair_virtual = false;
std::string g_pair_note;  // why it did not start
uint32_t g_pair_ms = 0;
int g_pair_rec = -1;      // the state last recorded

// Train t is one of them (with an imagined B the real one is not).
bool in_pair(int t) { return pair_active() && (t == 0 || !g_pair_virtual); }

void model_key(int hub, char* k) { snprintf(k, 8, "h%d", hub); }
void Train::load_model() {
  char k[8];
  model_key(hub_no(), k);
  pipe().speed.reset();
  Preferences p;
  if (p.begin("speed", true)) {
    const String v = p.getString(k, "");
    if (v.length()) pipe().speed.load(v.c_str());
    p.end();
  }
  model_hub = hub_no();
  model_saved_n = pipe().speed.samples();
}
void Train::save_model() {
  if (!used()) return;
  char k[8];
  model_key(model_hub, k);
  Preferences p;
  if (!p.begin("speed", false)) return;
  p.putString(k, pipe().speed.save().c_str());
  p.end();
  model_saved_n = pipe().speed.samples();
}

void on_recv(const uint8_t* mac, const uint8_t* data, int len) {
  if (nodes::on_packet(mac, data, len)) return;  // a train node's, not the controller's
  trainlink::HubStatus s;
  if (len <= 0 || !trainlink::decode(data, size_t(len), &s)) return;
  portENTER_CRITICAL(&g_mux);
  if (!g_have_ctl) {
    memcpy(g_ctl, mac, 6);
    g_have_ctl = true;
  }
  if (memcmp(mac, g_ctl, 6) == 0) {
    g_rx = s;
    g_rx_ms = millis();
    g_rx_new = true;
  }
  portEXIT_CRITICAL(&g_mux);
}

bool peer() {
  if (!g_have_ctl) return false;
  if (!g_peer_added) {
    esp_now_peer_info_t p = {};
    memcpy(p.peer_addr, g_ctl, 6);
    p.channel = 0;  // the current one (the AP's)
    p.encrypt = false;
    if (esp_now_add_peer(&p) != ESP_OK) return false;
    g_peer_added = true;
    Serial.printf("drive: controller %02x:%02x:%02x:%02x:%02x:%02x\n", g_ctl[0], g_ctl[1], g_ctl[2],
                  g_ctl[3], g_ctl[4], g_ctl[5]);
  }
  return true;
}

void Train::send() {
  if (!used() || !peer()) return;
  trainlink::Speed s;
  s.seq = ++g_seq;
  s.hub = uint8_t(std::max(1, std::min(trainlink::kMaxHubs, hub_no())));
  // with the hub's min/max known we map and scale ourselves: POWER
  const bool pw = is_auto && mapped();
  s.mode = !is_auto ? trainlink::MANUAL : (pw ? trainlink::POWER : trainlink::AUTO);
  s.target = int8_t(!is_auto ? 0 : (pw ? power_now() : target));
  s.cap = 100;
  uint8_t b[trainlink::kMaxPacket];
  const size_t n = trainlink::encode(s, b);
  if (n) esp_now_send(g_ctl, b, n);
}

void Train::send_limits() {
  if (!peer()) return;
  lim.seq = ++g_seq;
  uint8_t b[trainlink::kMaxPacket];
  const size_t n = trainlink::encode(lim, b);
  if (n) esp_now_send(g_ctl, b, n);
}

void Train::set_auto(bool on) {
  if (on && is_auto && held) {  // stopped in AUTO: drive on
    set_target(g_settings.cruise_of(t));
    return;
  }
  if (on && !is_auto) target = ok() ? hub.effective : 0;
  is_auto = on;
  held = false;
  next_send = 0;  // now
}

void Train::set_target(int v) {
  if (!is_auto) set_auto(true);
  held = false;
  const int n = std::max(-100, std::min(100, v));
  if (n != target) next_send = 0;
  target = n;
}

void Train::report(uint32_t now) {
  (void)now;
  tracking::Pipeline& p = pipe();
  if (model_hub != hub_no()) load_model();
  const bool known = ok();
  // the setting: with min/max known the motor power (what we send in AUTO,
  // what the controller reports in MANUAL), and the voltage at the motor
  // from it and the hub battery; else the request alone (an old controller)
  int pct = 0;
  float level = -1.0f;
  if (known && mapped()) {
    pct = is_auto ? power_now() : hub.power;
    level = trainlink::motor_level(pct, hub.battery_mv);
  } else if (known) {
    pct = is_auto ? target : hub.effective;
  }
  p.set_drive(known, pct, level);
  const bool rec = sdlog::recording();
  if (known != drv_known || pct != drv_pct || (rec && !was_rec) ||
      std::fabs(level - drv_level) >= 1.0f) {
    // on train A's clock: B's samples are placed on it, but B may be silent
    sdlog::push_drive(t == 0 || !p.sample_count() ? g_pipe.last_t_us() : p.last_t_us(), known, pct,
                      level, t);
    drv_level = level;
  }
  was_rec = rec;
  drv_known = known;
  drv_pct = pct;
  if (p.speed.samples() >= model_saved_n + 5) save_model();
}

void Train::loop(uint32_t now, float dt) {
  tracking::Pipeline& p = pipe();
  if (!g_replay.loaded) {
    if (g_was_replay) load_model();  // it may have learned from the recording
    report(now);
  }
  // CAL: ends on STOP, AUTO off or a knob taking over
  if (cal && (!is_auto || held)) cal = false;
  if (cal && p.speed.samples() - cal_n0 >= kCalCurves) {
    cal_n0 = p.speed.samples();
    if (++cal_step >= kCalSteps) {
      cal = false;
      save_model();
      set_target(g_settings.cruise_of(t));  // the stop program (if any) takes over from here
    }
  }
  if (cal && !mapped() && target != kCal[cal_step]) {
    target = kCal[cal_step];
    next_send = 0;
  }
  // the last stretch before a stop: at the hub's min power (request 1) when
  // the min/max are known, else 15 %
  stop.stop().set_crawl(mapped() ? 1 : 15);
  // min/max asked for: until the controller shows them
  if (lim_tries > 0 && linked() && hub.min_power == lim.min_power && hub.max_power == lim.max_power)
    lim_tries = 0;
  if (lim_tries > 0 && int32_t(now - lim_next) >= 0) {
    --lim_tries;
    lim_next = now + 500;
    send_limits();
  }
  // the stop program: the station, switches, and the crossing rule's gate
  int want = target;
  if (in_pair(t) && is_auto) {
    if (cmd.drive) {
      tracking::StopRules r = g_settings.stop_rules();
      r.split = r.trail = false;
      r.station = r.station && t == 0 && g_pair.state() == coord::RunTrains::State::RUN;
      const int cruise = g_settings.cruise_of(t);
      want = stop.update(dt, p, r, p.yaw.stationary(), cmd.slow ? std::min(kSlow, cruise) : cruise,
                         cmd.gate);
    } else {
      want = 0;
      stop.reset();
    }
  } else if (program(t)) {
    want = stop.update(dt, p, g_settings.stop_rules(), p.yaw.stationary(), g_settings.cruise_of(t));
  } else {
    stop.reset();
  }
  if (want != target) {
    target = want;
    next_send = 0;
  }
  if (int32_t(now - next_send) >= 0) {
    next_send = now + trainlink::kSpeedPeriodMs;
    send();
  }
}

std::vector<coord::RunIn> pair_in() {
  std::vector<coord::RunIn> v(g_pair_virtual ? 1 : kTrains);
  for (int i = 0; i < int(v.size()); i++) {
    Train& q = g_train[i];
    v[i].p = &q.pipe();
    v[i].controlled = q.ok() && q.is_auto;
    // B: its packets arrive and it knows which way is up (after a restart: from its status)
    v[i].sensor = i == 0 || (nodes::streaming() && q.pipe().yaw.calibrated());
    v[i].stop_cm = q.stop.stop().needs_cm(q.pipe().speed_cms());
  }
  return v;
}

void pair_loop(uint32_t now) {
  if (!pair_active()) return;
  if (g_replay.loaded) {
    pair_end();
    return;
  }
  // 50 Hz is plenty
  if (now - g_pair_ms < 20) return;
  const float dt = std::min(0.2f, (now - g_pair_ms) / 1000.0f);
  g_pair_ms = now;
  const auto& c = g_pair.update(dt, pair_in());
  for (int i = 0; i < kTrains; i++) g_train[i].cmd = i < int(c.size()) ? c[i] : coord::RunCmd();
  // into the recording: state, holder of the first zone, what each train does
  const auto& o = g_pair.crossing().out();
  const bool run = g_pair.state() == coord::RunTrains::State::RUN && o.size() >= 2;
  const int holder = run && g_pair.crossing().zones() ? g_pair.crossing().holder(0) : -1;
  const int wa = run ? int(o[0].why) : 0, wb = run ? int(o[1].why) : 0;
  const int key = int(g_pair.state()) * 1000 + (holder + 1) * 200 + wa * 12 + wb;
  if (sdlog::recording() && key != g_pair_rec) {
    sdlog::push_pair(g_pipe.last_t_us(), int(g_pair.state()), holder, wa, wb);
    g_pair_rec = key;
  }
}

}  // namespace

bool enabled() { return DRIVE_ENABLED && g_started; }

void begin() {
  for (int i = 0; i < kTrains; i++) g_train[i].t = i;
#if DRIVE_ENABLED
  // net::begin() put Wi-Fi in station mode; ESP-NOW follows its channel.
  // Power save off: it would miss ESP-NOW frames (no Bluetooth on the CoreS3).
  WiFi.setSleep(false);
  if (esp_now_init() != ESP_OK) {
    Serial.println("drive: esp_now_init failed");
    return;
  }
  esp_now_register_recv_cb(on_recv);
  nodes::begin();
  g_started = true;
#endif
}

void loop() {
  if (!g_started) return;
  const uint32_t now = millis();
  if (g_rx_new) {
    portENTER_CRITICAL(&g_mux);
    const trainlink::HubStatus s = g_rx;
    g_rx_new = false;
    portEXIT_CRITICAL(&g_mux);
    for (int i = 0; i < s.n; i++)
      for (Train& q : g_train) {
        if (s.hubs[i].hub != q.hub_no()) continue;
        q.hub = s.hubs[i];
        // the knob took the train over: back to MANUAL (sending MANUAL tells
        // the controller we saw it)
        if (q.hub.knob_took_over && q.is_auto) {
          q.is_auto = false;
          q.knob_ms = now;
        }
      }
  }
  const float dt = g_prog_ms ? (now - g_prog_ms) / 1000.0f : 0.0f;
  g_prog_ms = now;
  pair_loop(now);
  for (Train& q : g_train) q.loop(now, dt);
  g_was_replay = g_replay.loaded;  // the replay feeds its own settings (#drv lines)
}

bool linked() { return g_started && g_rx_ms && millis() - g_rx_ms < kLinkMs; }
bool hub_ok(int t) { return train(t).ok(); }
const trainlink::HubState& hub(int t) { return train(t).hub; }

void set_auto(bool on, int t) {
  if (in_pair(t) && on && train(t).is_auto) {  // GO on either train's strip
    pair_go();
    return;
  }
  if (in_pair(t) && !on) pair_end();
  train(t).set_auto(on);
}
bool is_auto(int t) { return train(t).is_auto; }
void set_target(int v, int t) {
  if (in_pair(t)) return;  // the cruise speed is what can be changed
  train(t).set_target(v);
}
int target(int t) { return train(t).target; }
void stop(int t) {
  if (in_pair(t)) {
    pair_stop();
    return;
  }
  train(t).set_target(0);
  train(t).held = true;
}
bool held(int t) {
  // the pair: GO is the next thing to press
  if (in_pair(t))
    return g_pair.paused() || g_pair.state() == coord::RunTrains::State::PLACE ||
           g_pair.state() == coord::RunTrains::State::FAULT;
  return train(t).held;
}
bool program(int t) {
  const Train& q = train(t);
  if (in_pair(t)) return q.is_auto;
  const bool any = (g_settings.auto_station && t == 0 && g_pipe.has_station()) ||
                   g_settings.auto_split || g_settings.auto_trail;
  return q.is_auto && !q.held && any && !g_replay.loaded && !q.cal;
}

void start_cal(int t) {
  Train& q = train(t);
  if (!q.ok() || in_pair(t)) return;
  q.set_auto(true);
  q.cal = true;
  q.cal_step = 0;
  q.cal_n0 = q.pipe().speed.samples();
}
void stop_cal(int t) { train(t).cal = false; }
bool cal_active(int t) { return train(t).cal; }
int cal_pct(int t) {
  const Train& q = train(t);
  return !q.cal ? 0 : (q.mapped() ? q.cal_power_at(q.cal_step) : kCal[q.cal_step]);
}
bool power_mode(int t) { return train(t).mapped(); }
int power(int t) {
  const Train& q = train(t);
  return q.mapped() ? (q.is_auto ? q.power_now() : q.hub.power) : 0;
}
void set_limits(int lo, int hi, int t) {
  Train& q = train(t);
  if (!q.mapped()) return;
  hi = std::max(1, std::min(100, hi));
  lo = std::max(0, std::min(hi, lo));
  q.lim.hub = uint8_t(q.hub_no());
  q.lim.min_power = uint8_t(lo);
  q.lim.max_power = uint8_t(hi);
  q.lim_tries = 6;
  q.lim_next = 0;
}
int limit_min(int t) { return train(t).lim_tries > 0 ? train(t).lim.min_power : train(t).hub.min_power; }
int limit_max(int t) { return train(t).lim_tries > 0 ? train(t).lim.max_power : train(t).hub.max_power; }
int cal_step(int t) { return train(t).cal_step; }
int cal_steps() { return kCalSteps; }
int cal_done_here(int t) { return train(t).cal ? train(t).pipe().speed.samples() - train(t).cal_n0 : 0; }
int cal_curves() { return kCalCurves; }
void forget_model(int t) {
  train(t).pipe().speed.reset();
  train(t).save_model();
}
const tracking::StopProgram& stops(int t) { return train(t).stop; }
bool knob_took_over(int t) { return train(t).knob_ms && millis() - train(t).knob_ms < kKnobShowMs; }

bool pair_start(bool virtual_b) {
  pair_end();
  g_pair_note.clear();
  g_pair_virtual = virtual_b;
  const int n = virtual_b ? 1 : kTrains;
  char b[64];
  if (g_replay.loaded) g_pair_note = "end the replay first";
  else if (!g_pipe.frozen()) g_pair_note = "freeze the map first (MAP)";
  else if (n > 1 && g_settings.hub(0) == g_settings.hub(1)) g_pair_note = "both trains have the same hub";
  for (int i = 0; i < n && g_pair_note.empty(); i++) {
    Train& q = g_train[i];
    const char c = char('A' + i);
    b[0] = 0;
    if (!q.ok()) snprintf(b, sizeof b, "%c: hub %d not connected", c, q.hub_no());
    else if (i == 1 && !nodes::streaming()) snprintf(b, sizeof b, "B: no data from its node");
    else if (!q.pipe().yaw.calibrated()) snprintf(b, sizeof b, "%c: let it stand still first", c);
    else if (!q.pipe().speed.ready()) snprintf(b, sizeof b, "%c: run CAL first (hub %d)", c, q.hub_no());
    g_pair_note = b;
  }
  if (!g_pair_note.empty()) return false;
  for (int i = 0; i < n; i++) {
    Train& q = g_train[i];
    q.cal = false;
    q.cmd = coord::RunCmd();
    q.stop.reset();
    q.set_target(0);  // AUTO, standing; the rule says when it goes
  }
  std::vector<coord::TrainSize> size(kTrains);
  for (int i = 0; i < kTrains; i++) {
    size[i].nose_cm = float(g_settings.nose_cm[i]);
    size[i].tail_cm = float(g_settings.tail_cm[i]);
  }
  g_pair_ms = millis();
  g_pair_rec = -1;
  if (!g_pair.start(pair_in(), size)) {
    g_pair_note = "map: both loops must be on it, frozen";
    g_pair.stop();
    return false;
  }
  return true;
}

void pair_go() {
  if (!pair_active()) return;
  for (int i = 0; i < (g_pair_virtual ? 1 : kTrains); i++)
    if (!g_train[i].is_auto) g_train[i].set_target(0);  // back from the knob
  if (g_pair.state() == coord::RunTrains::State::FAULT) pair_start(g_pair_virtual);
  else if (g_pair.state() == coord::RunTrains::State::PLACE) g_pair.go(pair_in());
  else g_pair.pause(false);
}
void pair_stop() {
  if (!pair_active()) return;
  g_pair.pause(true);
  // also one driven by its knob: it stands until GO (or the knob is turned again)
  for (int i = 0; i < (g_pair_virtual ? 1 : kTrains); i++)
    if (g_train[i].ok() && !g_train[i].is_auto) g_train[i].set_target(0);
}
void pair_end() {
  if (!g_pair.active()) return;
  g_pair.stop();
  for (int i = 0; i < (g_pair_virtual ? 1 : kTrains); i++) {
    g_train[i].pipe().gloc.set_loop(nullptr);
    g_train[i].cmd = coord::RunCmd();
    if (!g_train[i].is_auto) continue;
    g_train[i].set_target(0);
    g_train[i].held = true;
  }
}
bool pair_active() { return g_pair.active(); }
const coord::RunTrains& pair() { return g_pair; }
std::string pair_text() { return g_pair.active() ? g_pair.text() : g_pair_note; }

}  // namespace drive
