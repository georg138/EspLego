#include "net.h"

#include <ArduinoOTA.h>
#include <M5Unified.h>
#include <WiFi.h>

#include "imu_task.h"
#include "sdlog.h"
#include "web.h"

#if __has_include("secrets.h")
#include "secrets.h"
#define LINK_ENABLED 1
#else
#define LINK_ENABLED 0
#endif

namespace net {
namespace {

char g_ip[16] = "";
volatile bool g_ota_active = false;

#if LINK_ENABLED
bool g_ota_started = false;

// Progress drawn straight to the LCD: ArduinoOTA.handle() blocks the main loop
// for the whole upload, so the normal UI does not run.
void draw_ota(const char* line1, int pct, uint16_t col) {
  sdlog::bus_lock();  // the LCD shares its SPI pins with the SD card
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setFont(&fonts::Font4);
  M5.Display.setTextColor(col);
  M5.Display.setTextDatum(middle_center);
  M5.Display.drawString(line1, 160, 90);
  if (pct >= 0) {
    M5.Display.drawRect(40, 130, 240, 20, TFT_WHITE);
    M5.Display.fillRect(42, 132, 236 * pct / 100, 16, col);
  }
  M5.Display.setTextDatum(top_left);
  sdlog::bus_unlock();
}

void start_ota() {
  ArduinoOTA.setHostname(TRACKER_HOSTNAME);
#ifdef OTA_PASSWORD
  ArduinoOTA.setPassword(OTA_PASSWORD);
#endif
  ArduinoOTA.setRebootOnSuccess(true);
  ArduinoOTA.onStart([] {
    g_ota_active = true;
    // A recording would race the flash writes for nothing; the IMU task stops
    // touching I2C so the upload gets the CPU and bus to itself.
    if (sdlog::recording()) sdlog::stop_recording();
    imu::set_paused(true);
    draw_ota("OTA update", 0, TFT_CYAN);
  });
  ArduinoOTA.onProgress([](unsigned done, unsigned total) {
    static int last = -1;
    const int pct = total ? int(uint64_t(done) * 100 / total) : 0;
    if (pct == last) return;
    last = pct;
    char b[24];
    snprintf(b, sizeof b, "OTA update %d%%", pct);
    draw_ota(b, pct, TFT_CYAN);
  });
  ArduinoOTA.onEnd([] {
    g_ota_active = false;
    draw_ota("OTA done, rebooting", 100, TFT_GREEN);
  });
  ArduinoOTA.onError([](ota_error_t e) {
    g_ota_active = false;
    Serial.printf("OTA error %u\n", unsigned(e));
    draw_ota("OTA failed", -1, TFT_RED);
    delay(1500);
    imu::set_paused(false);
  });
  ArduinoOTA.begin();
  g_ota_started = true;
  Serial.printf("OTA ready: %s.local (%s)\n", TRACKER_HOSTNAME, g_ip);
}
#endif

}  // namespace

void begin() {
#if LINK_ENABLED
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(TRACKER_HOSTNAME);
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);  // non-blocking; loop() notices the connect
#endif
}

void loop() {
#if LINK_ENABLED
  const bool up = WiFi.status() == WL_CONNECTED;
  if (up && !g_ip[0]) {
    snprintf(g_ip, sizeof g_ip, "%s", WiFi.localIP().toString().c_str());
    if (!g_ota_started) start_ota();
    web::begin();
  } else if (!up && g_ip[0]) {
    g_ip[0] = 0;
  }
  if (g_ota_started) ArduinoOTA.handle();
#endif
}

State state() {
#if LINK_ENABLED
  return g_ip[0] ? State::kReady : State::kConnecting;
#else
  return State::kOff;
#endif
}

const char* ip() { return g_ip; }
bool ota_active() { return g_ota_active; }

const char* hostname() {
#if LINK_ENABLED
  return TRACKER_HOSTNAME;
#else
  return "";
#endif
}

}  // namespace net
