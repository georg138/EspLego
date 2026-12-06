#include "drive.h"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>

#include <algorithm>
#include <cstring>

#include "app.h"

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
uint32_t g_prog_ms = 0;
uint16_t g_seq = 0;
uint32_t g_next_send = 0;
uint32_t g_knob_ms = 0;

void on_recv(const uint8_t* mac, const uint8_t* data, int len) {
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

void send() {
  if (!g_have_ctl) return;
  if (!g_peer_added) {
    esp_now_peer_info_t p = {};
    memcpy(p.peer_addr, g_ctl, 6);
    p.channel = 0;  // the current one (the AP's)
    p.encrypt = false;
    if (esp_now_add_peer(&p) != ESP_OK) return;
    g_peer_added = true;
    Serial.printf("drive: controller %02x:%02x:%02x:%02x:%02x:%02x\n", g_ctl[0], g_ctl[1], g_ctl[2],
                  g_ctl[3], g_ctl[4], g_ctl[5]);
  }
  trainlink::Speed s;
  s.seq = ++g_seq;
  s.hub = uint8_t(std::max(1, std::min(trainlink::kMaxHubs, g_settings.drive_hub)));
  s.mode = g_auto ? trainlink::AUTO : trainlink::MANUAL;
  s.target = int8_t(g_auto ? g_target : 0);
  s.cap = 100;
  uint8_t b[trainlink::kMaxPacket];
  const size_t n = trainlink::encode(s, b);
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
  return g_auto && !g_held && any && !g_replay.loaded;
}
const tracking::StopProgram& stops() { return g_stop; }
bool knob_took_over() { return g_knob_ms && millis() - g_knob_ms < kKnobShowMs; }

}  // namespace drive
