#include "nodes.h"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_heap_caps.h>
#include <esp_now.h>
#include <esp_timer.h>

#include <cstring>

#include "spsc_ring.h"
#include "trainlink.h"

namespace nodes {
namespace {

constexpr int kNodeB = 1;               // the node that is train B
constexpr size_t kRing = 1024;          // ~5 s of samples
constexpr uint32_t kOnlineMs = 2000;
constexpr uint32_t kRelearnMs = 30000;  // silence after which another MAC may take over
constexpr uint32_t kBeaconMs = 1000;

const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

// written by the Wi-Fi task, read by the main loop (under g_mux where it is more than a word)
tracking::SpscRing<tracking::Sample> g_ring;
trainlink::ImuReassembler g_re;
uint8_t g_mac[6] = {};
bool g_have_mac = false;
volatile uint32_t g_last_rx_ms = 0;
volatile bool g_seen = false;
bool g_have_base = false, g_have_boot = false;
uint8_t g_boot = 0;
int64_t g_base_us = 0;
uint32_t g_resyncs_seen = 0;
volatile bool g_restart = false;
trainlink::NodeStatus g_status;
volatile bool g_have_status = false;
volatile bool g_cal_new = false;
uint32_t g_status_boot = 0x100;  // the boot id the calibration was last taken for (none yet)

// main loop
uint32_t g_beacon_ms = 0, g_pps_ms = 0, g_pps_packets = 0, g_pps = 0;
uint16_t g_beacon_seq = 0;
bool g_up = false;  // ESP-NOW is running (drive::begin() got it going)

// Which node frames count: the remembered MAC, or any when none/long silent.
bool accept(const uint8_t* mac) {
  const uint32_t now = millis();
  if (g_have_mac && memcmp(mac, g_mac, 6) != 0) {
    if (g_seen && now - g_last_rx_ms < kRelearnMs) return false;
    g_re.reset();
    g_have_base = g_have_boot = false;
  }
  memcpy(g_mac, mac, 6);
  g_have_mac = true;
  return true;
}

void on_imu(const uint8_t* mac, const trainlink::Imu& p) {
  if (p.node != kNodeB || !accept(mac)) return;
  trainlink::ImuOut out[trainlink::ImuReassembler::kMaxOut];
  const size_t n = g_re.push(p, out);
  g_last_rx_ms = millis();
  g_seen = true;
  if (g_have_boot && p.boot != g_boot) {
    g_restart = true;
    g_have_base = false;
  }
  g_boot = p.boot;
  g_have_boot = true;
  if (n == 0) return;
  // The node's clock, placed on ours at the first sample after a (re)start: only differences
  // matter to the pipeline, and a recording keeps both trains on one timeline.
  if (!g_have_base || g_re.resyncs() != g_resyncs_seen) {
    g_base_us = esp_timer_get_time() - out[n - 1].t_us;
    g_resyncs_seen = g_re.resyncs();
    g_have_base = true;
  }
  for (size_t i = 0; i < n; i++) {
    tracking::Sample s;
    s.t_us = g_base_us + out[i].t_us;
    s.gx = out[i].g[0]; s.gy = out[i].g[1]; s.gz = out[i].g[2];
    s.ax = out[i].a[0]; s.ay = out[i].a[1]; s.az = out[i].a[2];
    g_ring.push(s);
  }
}

void on_status(const uint8_t* mac, const trainlink::NodeStatus& s) {
  if (s.node != kNodeB || !accept(mac)) return;
  portENTER_CRITICAL(&g_mux);
  g_status = s;
  g_have_status = true;
  if (s.cal_valid && s.boot != g_status_boot) g_cal_new = true;
  portEXIT_CRITICAL(&g_mux);
}

}  // namespace

void begin() {
  auto* store = static_cast<tracking::Sample*>(
      heap_caps_malloc(kRing * sizeof(tracking::Sample), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
  if (!store) store = static_cast<tracking::Sample*>(malloc(kRing * sizeof(tracking::Sample)));
  g_ring.init(store, store ? kRing : 2);
  esp_now_peer_info_t p = {};
  memcpy(p.peer_addr, kBroadcast, 6);
  p.channel = 0;
  p.encrypt = false;
  esp_now_add_peer(&p);
  g_up = true;
}

bool on_packet(const uint8_t* mac, const uint8_t* data, int len) {
  if (len <= 0) return false;
  switch (trainlink::type_of(data, size_t(len))) {
    case trainlink::IMU: {
      trainlink::Imu p;
      if (trainlink::decode(data, size_t(len), &p)) on_imu(mac, p);
      return true;
    }
    case trainlink::NODE_STATUS: {
      trainlink::NodeStatus s;
      if (trainlink::decode(data, size_t(len), &s)) on_status(mac, s);
      return true;
    }
    case trainlink::BEACON:  // another tracker's: not for us
      return true;
    default:
      return false;
  }
}

void loop() {
  if (!g_up) return;
  const uint32_t now = millis();
  if (now - g_pps_ms >= 1000) {
    const uint32_t pk = g_re.packets();
    g_pps = (pk - g_pps_packets) * 1000 / (now - g_pps_ms);
    g_pps_packets = pk;
    g_pps_ms = now;
  }
  if (now - g_beacon_ms >= kBeaconMs) {
    g_beacon_ms = now;
    trainlink::Beacon b;
    b.seq = ++g_beacon_seq;
    b.channel = uint8_t(WiFi.channel());
    uint8_t buf[trainlink::kMaxPacket];
    const size_t n = trainlink::encode(b, buf);
    if (n) esp_now_send(kBroadcast, buf, n);
  }
}

bool pop(tracking::Sample& s) { return g_ring.pop(s); }
bool online() { return g_seen && millis() - g_last_rx_ms < kOnlineMs; }

bool streaming() { return g_seen && millis() - g_last_rx_ms < 500; }

Info info() {
  Info i;
  i.online = online();
  i.seen = g_seen;
  i.packets = g_re.packets();
  i.duplicates = g_re.duplicates();
  i.recovered = g_re.recovered();
  i.lost = g_re.lost();
  i.resyncs = g_re.resyncs();
  i.pps = i.online ? g_pps : 0;
  i.ring_dropped = uint32_t(g_ring.dropped());
  portENTER_CRITICAL(&g_mux);
  if (g_have_status) {
    i.status = true;
    i.battery_mv = g_status.battery_mv;
    i.charging = g_status.charging;
    i.rate_hz = g_status.rate_hz;
    i.node_dropped = g_status.dropped;
    i.node_overflow = g_status.overflow;
    i.boot = g_status.boot;
  }
  memcpy(i.mac, g_mac, 6);
  portEXIT_CRITICAL(&g_mux);
  return i;
}

bool take_restart() {
  if (!g_restart) return false;
  g_restart = false;
  return true;
}

bool take_cal(float bias[3], float up[3]) {
  if (!g_cal_new) return false;
  portENTER_CRITICAL(&g_mux);
  const trainlink::NodeStatus s = g_status;
  g_cal_new = false;
  g_status_boot = s.boot;
  portEXIT_CRITICAL(&g_mux);
  for (int i = 0; i < 3; i++) {
    bias[i] = float(s.bias_mdps[i]) / 1000.0f;
    up[i] = float(s.up_e4[i]) / 10000.0f;
  }
  return true;
}

}  // namespace nodes
