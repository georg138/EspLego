#include "ota.h"

#include <ArduinoOTA.h>
#include <M5Unified.h>
#include <WiFi.h>

#include "imu.h"
#include "node_config.h"
#include "radio.h"

namespace ota {

void hostname(char* out, unsigned n) {
  uint8_t m[6] = {};
  WiFi.macAddress(m);
  snprintf(out, n, "esplego-node-%02x%02x", m[4], m[5]);
}

#if NODE_HAS_WIFI
namespace {

void show(const char* l1, const char* l2, uint16_t col) {
  M5.Display.wakeup();
  M5.Display.setBrightness(60);
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextColor(col);
  M5.Display.setTextSize(1);
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setCursor(4, 8);
  M5.Display.println(l1);
  M5.Display.setCursor(4, 40);
  M5.Display.println(l2);
}

}  // namespace
#endif

void run() {
#if NODE_HAS_WIFI
  char host[32];
  hostname(host, sizeof host);
  radio::stop();
  nimu::set_paused(true);
  show("OTA", "joining Wi-Fi", TFT_CYAN);
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(host);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  const uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) delay(100);
  if (WiFi.status() != WL_CONNECTED) {
    show("OTA", "no Wi-Fi", TFT_RED);
    delay(2000);
    ESP.restart();
  }
  ArduinoOTA.setHostname(host);
#ifdef OTA_PASSWORD
  ArduinoOTA.setPassword(OTA_PASSWORD);
#endif
  ArduinoOTA.setRebootOnSuccess(true);
  ArduinoOTA.onStart([] { show("OTA", "uploading...", TFT_CYAN); });
  ArduinoOTA.onEnd([] { show("OTA", "done, rebooting", TFT_GREEN); });
  ArduinoOTA.onError([](ota_error_t e) {
    Serial.printf("OTA error %u\n", unsigned(e));
    show("OTA", "failed", TFT_RED);
    delay(1500);
    ESP.restart();
  });
  ArduinoOTA.begin();
  char l2[48];
  snprintf(l2, sizeof l2, "%s.local", host);
  show("OTA ready", l2, TFT_GREEN);
  Serial.printf("OTA ready: %s (%s)\n", l2, WiFi.localIP().toString().c_str());
  const uint32_t t1 = millis();
  while (millis() - t1 < 5UL * 60 * 1000) {
    ArduinoOTA.handle();
    M5.update();
    if (M5.BtnA.wasClicked()) break;
    delay(5);
  }
  ESP.restart();
#else
  M5.Display.wakeup();
  M5.Display.setBrightness(60);
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setTextColor(TFT_YELLOW);
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setCursor(4, 8);
  M5.Display.println("OTA off:");
  M5.Display.println("no Wi-Fi in");
  M5.Display.println("secrets.h");
  delay(2500);
  M5.Display.setBrightness(0);
  M5.Display.sleep();
#endif
}

}  // namespace ota
