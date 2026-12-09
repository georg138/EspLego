#include "radio.h"

#include "ble.h"

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>

#include <cstdio>
#include <cstring>

#include "config.h"

namespace radio {
namespace {

const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
QueueHandle_t g_q = nullptr;   // Speed
QueueHandle_t g_lq = nullptr;  // Limits
uint8_t g_coord[6] = {};
volatile bool g_have_coord = false;
volatile bool g_learn = false;  // accept the first sender, remember it
volatile uint32_t g_rx = 0;
volatile uint32_t g_sent = 0;  // frames the coordinator sent (from its seq numbers)
uint16_t g_last_seq = 0;
uint8_t g_channel = 0;
bool g_scanning = false;
uint32_t g_next_scan = 0;
bool g_ota = false, g_ota_started = false, g_ota_awake = false;
Preferences g_prefs;

bool parse_mac(const char* s, uint8_t* out) {
  unsigned v[6];
  if (!s || std::sscanf(s, "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) != 6)
    return false;
  for (int i = 0; i < 6; i++) out[i] = uint8_t(v[i]);
  return true;
}

void on_recv(const uint8_t* mac, const uint8_t* data, int len) {
  trainlink::Speed s;
  if (len <= 0) return;
  trainlink::Limits l;
  if (trainlink::decode(data, size_t(len), &l)) {
    // only from the coordinator we already know
    if (g_have_coord && memcmp(mac, g_coord, 6) == 0) xQueueSend(g_lq, &l, 0);
    return;
  }
  if (!trainlink::decode(data, size_t(len), &s)) return;
  if (g_have_coord) {
    if (memcmp(mac, g_coord, 6) != 0) return;
  } else if (g_learn) {
    memcpy(g_coord, mac, 6);
    g_have_coord = true;  // stored to NVS from loop()
  } else {
    return;
  }
  g_rx = g_rx + 1;
  const uint16_t gap = uint16_t(s.seq - g_last_seq);
  g_sent = g_sent + ((g_rx == 1 || gap > 100) ? 1 : gap);  // first or restarted: count 1
  g_last_seq = s.seq;
  xQueueSend(g_q, &s, 0);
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

}  // namespace

void begin() {
  g_q = xQueueCreate(16, sizeof(trainlink::Speed));
  g_lq = xQueueCreate(4, sizeof(trainlink::Limits));
  g_prefs.begin("ctl", false);
  if (parse_mac(COORDINATOR_MAC, g_coord)) {
    g_have_coord = true;
  } else if (g_prefs.getBytes("coord", g_coord, 6) == 6) {
    g_have_coord = true;
  } else {
    g_learn = true;
  }
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  // the channel of the last boot until the scan finds the AP again
  const uint8_t ch = g_prefs.getUChar("chan", 0);
  if (ch) {
    g_channel = 0;
    set_channel(ch);
  }
  if (esp_now_init() != ESP_OK) {
    Serial.println("radio: esp_now_init failed");
    return;
  }
  esp_now_register_recv_cb(on_recv);
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, kBroadcast, 6);
  peer.channel = 0;  // the current one
  peer.encrypt = false;
  esp_now_add_peer(&peer);
  WiFi.scanNetworks(true, true, false, 300, 0, WIFI_SSID);  // directed probe: finds a hidden SSID too
  g_scanning = true;
}

void loop(uint32_t now) {
  if (g_learn && g_have_coord) {
    g_learn = false;
    g_prefs.putBytes("coord", g_coord, 6);
    Serial.printf("radio: coordinator %02x:%02x:%02x:%02x:%02x:%02x\n", g_coord[0], g_coord[1],
                  g_coord[2], g_coord[3], g_coord[4], g_coord[5]);
  }
  if (g_scanning) {
    const int n = WiFi.scanComplete();
    if (n == WIFI_SCAN_RUNNING) return;
    g_scanning = false;
    uint8_t found = 0;
    for (int i = 0; i < n; i++)
      if (WiFi.SSID(i) == WIFI_SSID) found = uint8_t(WiFi.channel(i));
    WiFi.scanDelete();
    // the scan hopped channels: back to ours
    const uint8_t keep = found ? found : g_channel;
    g_channel = 0;
    set_channel(keep);
    if (!found) {
      Serial.printf("radio: AP not found among %d networks, retrying in 30 s\n", n);
      g_next_scan = now + 30000;
    }
  } else if (g_next_scan && int32_t(now - g_next_scan) >= 0 && !g_ota) {
    g_next_scan = 0;
    WiFi.scanNetworks(true, true, false, 300, 0, WIFI_SSID);  // directed probe: finds a hidden SSID too
    g_scanning = true;
  }
  if (g_ota) {
    // Wi-Fi may leave modem sleep (needed next to Bluetooth) once BLE is off:
    // with it, pings took 0.1-0.8 s and uploads broke off.
    if (!g_ota_awake && ble::off()) {
      g_ota_awake = true;
      WiFi.setSleep(false);
      Serial.println("radio: Wi-Fi power save off (OTA)");
    }
    if (!g_ota_started && WiFi.status() == WL_CONNECTED) {
      ArduinoOTA.setHostname(cfg::kHostname);
      ArduinoOTA.setPassword(OTA_PASSWORD);
      ArduinoOTA.onStart([] { Serial.println("radio: OTA upload started"); });
      ArduinoOTA.onError([](ota_error_t e) { Serial.printf("radio: OTA error %d\n", int(e)); });
      ArduinoOTA.begin();
      g_ota_started = true;
      Serial.printf("radio: OTA ready at %s (%s.local)\n", WiFi.localIP().toString().c_str(),
                    cfg::kHostname);
    }
    if (g_ota_started) ArduinoOTA.handle();
  }
}

bool poll(trainlink::Speed* s) { return g_q && xQueueReceive(g_q, s, 0) == pdTRUE; }
bool poll(trainlink::Limits* l) { return g_lq && xQueueReceive(g_lq, l, 0) == pdTRUE; }

void send_status(const trainlink::HubStatus& s) {
  if (g_scanning) return;
  uint8_t b[trainlink::kMaxPacket];
  const size_t n = trainlink::encode(s, b);
  if (n) esp_now_send(kBroadcast, b, n);
}

uint8_t channel() { return g_channel; }

void start_ota() {
  if (g_ota) return;
  g_ota = true;
  Serial.println("radio: OTA mode, joining Wi-Fi");
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}

bool ota_mode() { return g_ota; }
uint32_t rx_count() { return g_rx; }
uint32_t sent_count() { return g_sent; }

}  // namespace radio
