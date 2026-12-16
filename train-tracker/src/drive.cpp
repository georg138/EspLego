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
trainlink::HubState g_hub;
bool g_auto = false;
bool g_held = false;
int g_target = 0;
tracking::StopProgram g_stop;
// CAL: AUTO through these, each until the model learned 2 curves at it: motor
// powers at these shares of the hub's min..max (raw, as sent), or with an old
// controller (no min/max) these requests
constexpr float kCalShare[] = {0.1f, 0.4f, 0.7f, 1.0f};
constexpr int kCal[] = {25, 40, 55, 70};
constexpr int kCalSteps = sizeof kCal / sizeof kCal[0];
constexpr int kCalCurves = 2;
bool g_cal = false;
int g_cal_step = 0, g_cal_n0 = 0;
// the speed model (in g_pipe), kept per hub in NVS
int g_model_hub = 0, g_model_saved_n = 0;
bool g_was_replay = false, g_was_rec = false;
bool g_drv_known = false;
int g_drv_pct = 0;
float g_drv_level = -1;  // as last recorded
// min/max asked for on the AUTO screen: re-sent until the status shows them
trainlink::Limits g_lim;
int g_lim_tries = 0;
uint32_t g_lim_next = 0;

// The controller reports the hub's min/max: we map and scale, and send power.
bool mapped() { return linked() && g_hub.connected && trainlink::has_limits(g_hub); }
int cal_power_at(int step) {
  const int lo = g_hub.min_power, hi = g_hub.max_power;
  return int(std::lround(lo + (hi - lo) * kCalShare[step]));
}
// The motor power AUTO runs at now (mapped() only): CAL's raw power, else
// the request mapped onto min..max and scaled for the battery, as the
// controller would.
int power_now() {
  if (g_cal) return cal_power_at(g_cal_step);
  return trainlink::power_for_request(g_target, g_hub);
}

void model_key(int hub, char* k) { snprintf(k, 8, "h%d", hub); }
void load_model(int hub) {
  char k[8];
  model_key(hub, k);
  g_pipe.speed.reset();
  Preferences p;
  if (p.begin("speed", true)) {
    const String t = p.getString(k, "");
    if (t.length()) g_pipe.speed.load(t.c_str());
    p.end();
  }
  g_model_hub = hub;
  g_model_saved_n = g_pipe.speed.samples();
}
void save_model() {
  char k[8];
  model_key(g_model_hub, k);
  Preferences p;
  if (!p.begin("speed", false)) return;
  p.putString(k, g_pipe.speed.save().c_str());
  p.end();
  g_model_saved_n = g_pipe.speed.samples();
}
uint32_t g_prog_ms = 0;
uint16_t g_seq = 0;
uint32_t g_next_send = 0;
uint32_t g_knob_ms = 0;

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

void send() {
  if (!peer()) return;
  trainlink::Speed s;
  s.seq = ++g_seq;
  s.hub = uint8_t(std::max(1, std::min(trainlink::kMaxHubs, g_settings.drive_hub)));
  // with the hub's min/max known we map and scale ourselves: POWER
  const bool pw = g_auto && mapped();
  s.mode = !g_auto ? trainlink::MANUAL : (pw ? trainlink::POWER : trainlink::AUTO);
  s.target = int8_t(!g_auto ? 0 : (pw ? power_now() : g_target));
  s.cap = 100;
  uint8_t b[trainlink::kMaxPacket];
  const size_t n = trainlink::encode(s, b);
  if (n) esp_now_send(g_ctl, b, n);
}

void send_limits() {
  if (!peer()) return;
  g_lim.seq = ++g_seq;
  uint8_t b[trainlink::kMaxPacket];
  const size_t n = trainlink::encode(g_lim, b);
  if (n) esp_now_send(g_ctl, b, n);
}

}  // namespace

bool enabled() { return DRIVE_ENABLED && g_started; }

void begin() {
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
    for (int i = 0; i < s.n; i++) {
      if (s.hubs[i].hub != g_settings.drive_hub) continue;
      g_hub = s.hubs[i];
      // the knob took the train over: back to MANUAL (sending MANUAL tells
      // the controller we saw it)
      if (g_hub.knob_took_over && g_auto) {
        g_auto = false;
        g_knob_ms = now;
      }
    }
  }
  // the speed setting the hub runs at, for the locator (and the recording)
  if (g_replay.loaded) {
    g_was_replay = true;  // the replay feeds its own (#drv lines)
  } else {
    // after a replay (it may have learned from the recording): the saved model
    if (g_was_replay || g_model_hub != g_settings.drive_hub) load_model(g_settings.drive_hub);
    g_was_replay = false;
    const bool known = linked() && g_hub.connected;
    // the setting: with min/max known the motor power (what we send in AUTO,
    // what the controller reports in MANUAL), and the voltage at the motor
    // from it and the hub battery; else the request alone (an old controller)
    int pct = 0;
    float level = -1.0f;
    if (known && mapped()) {
      pct = g_auto ? power_now() : g_hub.power;
      level = trainlink::motor_level(pct, g_hub.battery_mv);
    } else if (known) {
      pct = g_auto ? g_target : g_hub.effective;
    }
    g_pipe.set_drive(known, pct, level);
    const bool rec = sdlog::recording();
    if (known != g_drv_known || pct != g_drv_pct || (rec && !g_was_rec) ||
        std::fabs(level - g_drv_level) >= 1.0f) {
      sdlog::push_drive(g_pipe.last_t_us(), known, pct, level);
      g_drv_level = level;
    }
    g_was_rec = rec;
    g_drv_known = known;
    g_drv_pct = pct;
    if (g_pipe.speed.samples() >= g_model_saved_n + 5) save_model();
  }
  // CAL: ends on STOP, AUTO off or a knob taking over
  if (g_cal && (!g_auto || g_held)) g_cal = false;
  if (g_cal && g_pipe.speed.samples() - g_cal_n0 >= kCalCurves) {
    g_cal_n0 = g_pipe.speed.samples();
    if (++g_cal_step >= kCalSteps) {
      g_cal = false;
      save_model();
      set_target(g_settings.cruise);  // the stop program (if any) takes over from here
    }
  }
  if (g_cal && !mapped() && g_target != kCal[g_cal_step]) {
    g_target = kCal[g_cal_step];
    g_next_send = 0;
  }
  // the last stretch before a stop: at the hub's min power (request 1) when
  // the min/max are known, else 15 %
  g_stop.stop().set_crawl(mapped() ? 1 : 15);
  // min/max asked for: until the controller shows them
  if (g_lim_tries > 0 && linked() && g_hub.min_power == g_lim.min_power &&
      g_hub.max_power == g_lim.max_power)
    g_lim_tries = 0;
  if (g_lim_tries > 0 && int32_t(now - g_lim_next) >= 0) {
    --g_lim_tries;
    g_lim_next = now + 500;
    send_limits();
  }
  // the station program
  const float dt = g_prog_ms ? (now - g_prog_ms) / 1000.0f : 0.0f;
  g_prog_ms = now;
  if (program()) {
    const int t = g_stop.update(dt, g_pipe, g_settings.stop_rules(), g_pipe.yaw.stationary(),
                                g_settings.cruise);
    if (t != g_target) {
      g_target = t;
      g_next_send = 0;
    }
  } else {
    g_stop.reset();
  }
  if (int32_t(now - g_next_send) >= 0) {
    g_next_send = now + trainlink::kSpeedPeriodMs;
    send();
  }
}

bool linked() { return g_started && g_rx_ms && millis() - g_rx_ms < kLinkMs; }
const trainlink::HubState& hub() { return g_hub; }

void set_auto(bool on) {
  if (on && g_auto && g_held) {  // stopped in AUTO: drive on
    set_target(g_settings.cruise);
    return;
  }
  if (on && !g_auto) g_target = linked() && g_hub.connected ? g_hub.effective : 0;
  g_auto = on;
  g_held = false;
  g_next_send = 0;  // now
}

bool is_auto() { return g_auto; }

void set_target(int v) {
  if (!g_auto) set_auto(true);
  g_held = false;
  const int t = std::max(-100, std::min(100, v));
  if (t != g_target) g_next_send = 0;
  g_target = t;
}

int target() { return g_target; }
void stop() {
  set_target(0);
  g_held = true;
}
bool held() { return g_held; }
bool program() {
  const bool any = (g_settings.auto_station && g_pipe.has_station()) || g_settings.auto_split ||
                   g_settings.auto_trail;
  return g_auto && !g_held && any && !g_replay.loaded && !g_cal;
}

void start_cal() {
  if (!linked() || !g_hub.connected) return;
  set_auto(true);
  g_cal = true;
  g_cal_step = 0;
  g_cal_n0 = g_pipe.speed.samples();
}
void stop_cal() { g_cal = false; }
bool cal_active() { return g_cal; }
int cal_pct() { return !g_cal ? 0 : (mapped() ? cal_power_at(g_cal_step) : kCal[g_cal_step]); }
bool power_mode() { return mapped(); }
int power() { return mapped() ? (g_auto ? power_now() : g_hub.power) : 0; }
void set_limits(int lo, int hi) {
  if (!mapped()) return;
  hi = std::max(1, std::min(100, hi));
  lo = std::max(0, std::min(hi, lo));
  g_lim.hub = uint8_t(g_settings.drive_hub);
  g_lim.min_power = uint8_t(lo);
  g_lim.max_power = uint8_t(hi);
  g_lim_tries = 6;
  g_lim_next = 0;
}
int limit_min() { return g_lim_tries > 0 ? g_lim.min_power : g_hub.min_power; }
int limit_max() { return g_lim_tries > 0 ? g_lim.max_power : g_hub.max_power; }
int cal_step() { return g_cal_step; }
int cal_steps() { return kCalSteps; }
int cal_done_here() { return g_cal ? g_pipe.speed.samples() - g_cal_n0 : 0; }
int cal_curves() { return kCalCurves; }
void forget_model() {
  g_pipe.speed.reset();
  save_model();
}
const tracking::StopProgram& stops() { return g_stop; }
bool knob_took_over() { return g_knob_ms && millis() - g_knob_ms < kKnobShowMs; }

}  // namespace drive
