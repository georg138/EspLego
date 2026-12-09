#include "ble.h"

#include <Arduino.h>
#include <NimBLEDevice.h>

#include <cstring>
#include <string>

#include "lwp3_protocol.h"

namespace ble {
namespace {

constexpr int kHubs = 5;
constexpr uint32_t kSeenMs = 5000;  // an advertisement this recent: try to connect
// Scanning in bursts, only while a hub is missing: a running scan takes the
// radio from Wi-Fi almost entirely (measured: 35-60 % of the coordinator's
// ESP-NOW frames lost while scanning, whatever the window; none with the scan
// stopped). A gap of 2.5 s loses at most a few of its 5 Hz frames.
constexpr uint32_t kScanBurstMs = 500;
constexpr uint32_t kScanGapMs = 2500;

QueueHandle_t g_q = nullptr;
std::string g_mac[kHubs];  // lower case, "" = unused
NimBLEClient* g_client[kHubs] = {};
NimBLERemoteCharacteristic* volatile g_chr[kHubs] = {};
volatile bool g_conn[kHubs] = {};
NimBLEAddress g_addr[kHubs];
volatile uint32_t g_seen_ms[kHubs] = {};
SemaphoreHandle_t g_lock = nullptr;  // g_addr
volatile bool g_off = false;         // deinitialised (OTA)
volatile uint32_t g_stop_at = 0;     // pause(): when to drop the links (0 = running)

void push(uint8_t hub, Kind k, const uint8_t* d = nullptr, size_t n = 0) {
  Event e;
  e.hub = hub;
  e.kind = k;
  e.len = uint8_t(n > sizeof e.data ? sizeof e.data : n);
  if (d && e.len) memcpy(e.data, d, e.len);
  xQueueSend(g_q, &e, 0);
}

int hub_of(NimBLEClient* c) {
  for (int i = 0; i < kHubs; i++)
    if (g_client[i] == c) return i;
  return -1;
}

class ScanCb : public NimBLEAdvertisedDeviceCallbacks {
  void onResult(NimBLEAdvertisedDevice* d) override {
    const std::string a = d->getAddress().toString();
    for (int i = 0; i < kHubs; i++) {
      if (g_mac[i].empty() || a != g_mac[i]) continue;
      xSemaphoreTake(g_lock, portMAX_DELAY);
      g_addr[i] = d->getAddress();
      xSemaphoreGive(g_lock);
      g_seen_ms[i] = millis();
    }
  }
};

class ClientCb : public NimBLEClientCallbacks {
  void onDisconnect(NimBLEClient* c) override {
    const int i = hub_of(c);
    if (i < 0) return;
    const bool was = g_conn[i];
    g_conn[i] = false;
    g_chr[i] = nullptr;
    if (was) push(uint8_t(i), DISCONNECTED);
  }
};

ScanCb g_scan_cb;
ClientCb g_client_cb;

bool allowed(int i) {
  if (i == 0) return !g_conn[4];  // hub 1 / hub 5: alternatives
  if (i == 4) return !g_conn[0];
  return true;
}

bool connect(int i) {
  NimBLEClient* c = g_client[i];
  xSemaphoreTake(g_lock, portMAX_DELAY);
  const NimBLEAddress addr = g_addr[i];
  xSemaphoreGive(g_lock);
  if (!c->connect(addr, true)) return false;
  NimBLERemoteService* s = c->getService(NimBLEUUID(lwp3::service_uuid()));
  NimBLERemoteCharacteristic* ch = s ? s->getCharacteristic(NimBLEUUID(lwp3::characteristic_uuid())) : nullptr;
  if (!ch || !ch->canNotify()) {
    c->disconnect();
    return false;
  }
  const uint8_t hub = uint8_t(i);
  const bool ok = ch->subscribe(
      true,
      [hub](NimBLERemoteCharacteristic*, uint8_t* d, size_t n, bool) { push(hub, NOTIFY, d, n); },
      true);
  if (!ok) {
    c->disconnect();
    return false;
  }
  g_chr[i] = ch;
  g_conn[i] = true;
  push(hub, READY);
  return true;
}

void task(void*) {
  NimBLEScan* scan = NimBLEDevice::getScan();
  uint32_t scan_since = 0, next_scan = 0;
  for (;;) {
    if (g_stop_at) {  // paused (OTA): no scanning, links dropped, radio left to Wi-Fi
      if (scan->isScanning()) scan->stop();
      const int32_t since = int32_t(millis() - g_stop_at);
      if (since >= 0)
        for (int i = 0; i < kHubs; i++)
          if (g_client[i] && g_client[i]->isConnected()) g_client[i]->disconnect();
      if (since >= 1500) {
        // Bluetooth off entirely: only then may Wi-Fi leave modem sleep
        for (int i = 0; i < kHubs; i++) {
          g_conn[i] = false;
          g_chr[i] = nullptr;
        }
        NimBLEDevice::deinit(true);
        Serial.println("ble: off (OTA)");
        g_off = true;
        vTaskDelete(nullptr);
      }
      vTaskDelay(pdMS_TO_TICKS(100));
      continue;
    }
    bool missing = false;
    for (int i = 0; i < kHubs; i++) {
      if (!g_mac[i].empty() && !g_conn[i] && allowed(i)) missing = true;
    }
    const uint32_t now = millis();
    if (scan->isScanning()) {
      if (now - scan_since >= kScanBurstMs) {
        scan->stop();
        next_scan = now + kScanGapMs;
      }
    } else if (missing && int32_t(now - next_scan) >= 0) {
      scan->start(0, nullptr, false);
      scan_since = now;
    }
    for (int i = 0; i < kHubs; i++) {
      if (g_mac[i].empty() || g_conn[i] || !allowed(i)) continue;
      const uint32_t seen = g_seen_ms[i];
      if (!seen || millis() - seen > kSeenMs) continue;
      if (scan->isScanning()) scan->stop();
      g_seen_ms[i] = 0;  // wait for a fresh advertisement before trying again
      Serial.printf("ble: connecting hub %d\n", i + 1);
      if (connect(i)) Serial.printf("ble: hub %d ready\n", i + 1);
      else Serial.printf("ble: hub %d connect failed\n", i + 1);
    }
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

}  // namespace

void begin(const char* const macs[5]) {
  g_q = xQueueCreate(64, sizeof(Event));
  g_lock = xSemaphoreCreateMutex();
  NimBLEDevice::init("");
  for (int i = 0; i < kHubs; i++) {
    g_mac[i] = macs[i] ? macs[i] : "";
    for (char& ch : g_mac[i]) ch = char(tolower(ch));
    if (g_mac[i].empty()) continue;
    g_client[i] = NimBLEDevice::createClient();
    g_client[i]->setClientCallbacks(&g_client_cb, false);
    g_client[i]->setConnectTimeout(5);
  }
  NimBLEScan* scan = NimBLEDevice::getScan();
  scan->setAdvertisedDeviceCallbacks(&g_scan_cb, true);
  scan->setActiveScan(false);
  // passive, 100 ms of every 160 ms (as the ESPHome config): leaves air time
  // for the hub links and ESP-NOW
  scan->setInterval(256);
  scan->setWindow(160);
  scan->setMaxResults(0);
  xTaskCreatePinnedToCore(task, "ble", 6144, nullptr, 2, nullptr, 0);
}

bool poll(Event* e) { return g_q && xQueueReceive(g_q, e, 0) == pdTRUE; }

bool write(int hub, const uint8_t* d, size_t n) {
  if (hub < 0 || hub >= kHubs || !g_conn[hub]) return false;
  NimBLERemoteCharacteristic* ch = g_chr[hub];
  return ch && ch->writeValue(d, n, false);
}

void pause() {
  if (!g_stop_at) g_stop_at = millis() + 500;  // the brake commands go out first
}

bool off() { return g_off; }

int connected_count() {
  int n = 0;
  for (int i = 0; i < kHubs; i++) n += g_conn[i];
  return n;
}

}  // namespace ble
