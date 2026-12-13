#include "radio.h"

#include <Arduino.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include <cstdio>
#include <cstring>

#include "node_config.h"
#include "trainlink.h"

namespace radio {
namespace {

constexpr uint32_t kLinkMs = 4000;      // no beacon for this long: not linked
constexpr uint32_t kHopAfterMs = 6000;  // not linked for this long (and no AP channel): hop
constexpr uint32_t kHopDwellMs = 1300;  // beacons come at 1 Hz
constexpr uint32_t kRescanMs = 30000;

const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint8_t g_coord[6] = {};
bool g_paired = false, g_fixed_mac = false;  // fixed: COORD_MAC, not learned
bool g_peer = false;
uint8_t g_channel = 0;
volatile uint32_t g_beacon_ms = 0;
volatile bool g_beacon_seen = false;
volatile bool g_learned = false;  // a MAC was learned in the callback: keep it (from loop())
volatile uint32_t g_ok = 0, g_fail = 0;
bool g_scanning = false, g_ap_channel = false;
uint32_t g_next_scan = 0, g_linked_ms = 0, g_hop_ms = 0;
Preferences g_prefs;
bool g_up = false;

#ifdef COORD_MAC
bool parse_mac(const char* s, uint8_t* out) {
  unsigned v[6];
  if (!s || sscanf(s, "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6)
    return false;
  for (int i = 0; i < 6; i++) out[i] = uint8_t(v[i]);
  return true;
}
#endif

void on_recv(const uint8_t* mac, const uint8_t* data, int len) {
  trainlink::Beacon b;
  if (len <= 0 || !trainlink::decode(data, size_t(len), &b)) return;
  if (g_paired) {
    if (memcmp(mac, g_coord, 6) != 0) return;
  } else {
    memcpy(g_coord, mac, 6);
    g_paired = true;
    g_learned = true;
  }
  g_beacon_ms = millis();
  g_beacon_seen = true;
}

void on_sent(const uint8_t*, esp_now_send_status_t st) {
  if (st == ESP_NOW_SEND_SUCCESS) g_ok = g_ok + 1;
  else g_fail = g_fail + 1;
}

void set_channel(uint8_t ch) {
  if (ch == 0 || ch == g_channel) return;
  esp_wifi_set_promiscuous(true);
  esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
  esp_wifi_set_promiscuous(false);
  g_channel = ch;
  g_prefs.putUChar("chan", ch);
  Serial.printf("radio: channel %u\n", ch);
}

void scan() {
#if NODE_HAS_WIFI
  WiFi.scanNetworks(true, true, false, 300, 0, WIFI_SSID);  // directed probe: finds a hidden SSID
  g_scanning = true;
#endif
}

void add_peer() {
  if (g_peer || !g_paired) return;
  esp_now_peer_info_t p = {};
  memcpy(p.peer_addr, g_coord, 6);
  p.channel = 0;  // the current one
  p.encrypt = false;
  if (esp_now_add_peer(&p) == ESP_OK) g_peer = true;
}

}  // namespace

void begin() {
  g_prefs.begin("node", false);
#ifdef COORD_MAC
  if (parse_mac(COORD_MAC, g_coord)) g_paired = g_fixed_mac = true;
#endif
  if (!g_paired && g_prefs.getBytes("coord", g_coord, 6) == 6) g_paired = true;
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setSleep(false);
  const uint8_t ch = g_prefs.getUChar("chan", 0);
  if (ch) set_channel(ch);
  if (esp_now_init() != ESP_OK) {
    Serial.println("radio: esp_now_init failed");
    return;
  }
  g_up = true;
  esp_now_register_recv_cb(on_recv);
  esp_now_register_send_cb(on_sent);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, kBroadcast, 6);
  peer.channel = 0;
  peer.encrypt = false;
  esp_now_add_peer(&peer);
  add_peer();
  g_linked_ms = millis();
  scan();
}

void loop(uint32_t now) {
  if (!g_up) return;
  if (g_learned) {
    g_learned = false;
    g_prefs.putBytes("coord", g_coord, 6);
    Serial.printf("radio: CoreS3 %02x:%02x:%02x:%02x:%02x:%02x\n", g_coord[0], g_coord[1],
                  g_coord[2], g_coord[3], g_coord[4], g_coord[5]);
  }
  add_peer();
  if (g_scanning) {
    const int n = WiFi.scanComplete();
    if (n == WIFI_SCAN_RUNNING) return;
    g_scanning = false;
#if NODE_HAS_WIFI
    uint8_t found = 0;
    for (int i = 0; i < n; i++)
      if (WiFi.SSID(i) == WIFI_SSID) found = uint8_t(WiFi.channel(i));
    WiFi.scanDelete();
    // the scan hopped channels: back to ours (or the AP's)
    const uint8_t keep = found ? found : g_channel;
    g_channel = 0;
    set_channel(keep);
    g_ap_channel = found != 0;
    if (!found) g_next_scan = now + kRescanMs;
#endif
    return;
  }
  if (g_next_scan && int32_t(now - g_next_scan) >= 0) {
    g_next_scan = 0;
    scan();
    return;
  }
  // Not linked for a while and no AP to take the channel from: listen for the beacon on every
  // channel.
  if (linked()) g_linked_ms = now;
  if (!g_ap_channel && now - g_linked_ms > kHopAfterMs && now - g_hop_ms >= kHopDwellMs) {
    g_hop_ms = now;
    set_channel(uint8_t(g_channel % 13 + 1));
  }
}

void forget_pairing() {
  if (g_fixed_mac) return;
  g_prefs.remove("coord");
  g_paired = false;
  g_peer = false;
}

bool paired() { return g_paired; }
bool linked() { return g_beacon_seen && millis() - g_beacon_ms < kLinkMs; }
uint8_t channel() { return g_channel; }
const uint8_t* coordinator() { return g_coord; }

bool send(const uint8_t* data, size_t len) {
  if (!g_up || !g_peer) return false;
  return esp_now_send(g_coord, data, len) == ESP_OK;
}

uint32_t sent_ok() { return g_ok; }
uint32_t sent_fail() { return g_fail; }

void stop() {
  if (!g_up) return;
  esp_now_deinit();
  g_up = false;
}

}  // namespace radio
