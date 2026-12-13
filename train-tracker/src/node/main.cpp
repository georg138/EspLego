// Train node: an M5Stack StickS3 riding a train. Streams its raw BMI270 data over ESP-NOW to
// the CoreS3 tracker (which tracks this train as train B). No tracking runs here; the display
// stays off (heat would show up as gyro drift) except for a few seconds after button A.
//   button A click      status on the display
//   button A hold 1.2 s Wi-Fi OTA (see ota.h)
//   button B hold 1.5 s deep sleep (button A wakes it)
// It also falls asleep by itself after kSleepAfterMs standing still off the charger.
#include <Arduino.h>
#include <M5Unified.h>
#include <driver/rtc_io.h>
#include <esp_sleep.h>

#include "imu.h"
#include "node_config.h"
#include "node_core.h"
#include "ota.h"
#include "radio.h"
#include "trainlink.h"

namespace {

constexpr uint32_t kSleepAfterMs = 3UL * 60 * 1000;
constexpr uint32_t kStatusMs = 1000;
constexpr uint32_t kShowMs = 5000;
constexpr uint32_t kOtaHoldMs = 1200;
constexpr uint32_t kSleepHoldMs = 1500;
constexpr uint32_t kCalGiveUpMs = 30000;

node::ImuBatcher g_batcher;
node::StillCal g_cal;
node::MotionWatch g_motion;
uint8_t g_boot = 0;
uint16_t g_status_seq = 0, g_dropped = 0;
uint32_t g_next_status = 0, g_show_until = 0, g_boot_ms = 0;
bool g_display_on = false;
bool g_usb = false, g_charging = false;
int g_batt_mv = 0;

void display_on(bool on) {
  if (on == g_display_on) return;
  g_display_on = on;
  if (on) {
    M5.Display.wakeup();
    M5.Display.setBrightness(60);
  } else {
    M5.Display.setBrightness(0);
    M5.Display.sleep();
  }
}

void draw_status(uint32_t now) {
  char host[32];
  ota::hostname(host, sizeof host);
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.setFont(&fonts::Font2);
  M5.Display.setTextSize(1);
  M5.Display.setTextColor(TFT_WHITE);
  int y = 6;
  auto line = [&](uint16_t col, const char* fmt, auto... a) {
    char b[40];
    snprintf(b, sizeof b, fmt, a...);
    M5.Display.setTextColor(col);
    M5.Display.setCursor(4, y);
    M5.Display.print(b);
    y += 20;
  };
  line(TFT_CYAN, "NODE %d", NODE_ID);
  line(TFT_WHITE, "%s", host + 7);  // node-xxxx
  line(g_batt_mv && g_batt_mv < 3500 ? TFT_RED : TFT_WHITE, "%d mV%s", g_batt_mv,
       g_charging ? " chg" : "");
  line(radio::linked() ? TFT_GREEN : (radio::paired() ? TFT_YELLOW : TFT_RED), "%s ch %u",
       radio::linked() ? "linked" : (radio::paired() ? "no beacon" : "unpaired"),
       unsigned(radio::channel()));
  line(TFT_WHITE, "%u Hz  ok %u", unsigned(nimu::rate_hz()), unsigned(radio::sent_ok()));
  line(radio::sent_fail() ? TFT_YELLOW : TFT_WHITE, "fail %u drop %u",
       unsigned(radio::sent_fail()), unsigned(g_dropped));
  line(g_cal.done() ? TFT_GREEN : TFT_YELLOW, "cal %s", g_cal.done() ? "ok" : "waiting");
  line(TFT_WHITE, "still %us", unsigned(g_motion.still_ms(now) / 1000));
}

void send_status(uint32_t now) {
  trainlink::NodeStatus s;
  s.seq = ++g_status_seq;
  s.node = NODE_ID;
  s.boot = g_boot;
  s.battery_mv = uint16_t(g_batt_mv > 0 ? g_batt_mv : 0);
  s.rate_hz = uint16_t(nimu::rate_hz());
  s.dropped = g_dropped;
  s.overflow = uint16_t(nimu::dropped() + nimu::missed());
  s.charging = g_charging;
  s.still = g_motion.still(now, 2000);
  if (g_cal.done()) {
    s.cal_valid = true;
    for (int i = 0; i < 3; i++) {
      s.bias_mdps[i] = int16_t(g_cal.bias()[i] * 1000.0f);
      s.up_e4[i] = int16_t(g_cal.up()[i] * 10000.0f);
    }
  }
  uint8_t buf[trainlink::kMaxPacket];
  const size_t n = trainlink::encode(s, buf);
  if (n && radio::linked()) radio::send(buf, n);
}

void deep_sleep() {
  display_on(false);
  radio::stop();
  while (M5.BtnA.isPressed()) {  // wake on the press: wait for the release first
    M5.update();
    delay(10);
  }
  rtc_gpio_pullup_en(GPIO_NUM_11);
  esp_sleep_enable_ext0_wakeup(GPIO_NUM_11, 0);  // button A (active low)
  Serial.println("deep sleep");
  Serial.flush();
  esp_deep_sleep_start();
}

void read_power() {
  nimu::i2c_lock();
  g_batt_mv = M5.Power.getBatteryVoltage();
  g_charging = M5.Power.isCharging() == m5::Power_Class::is_charging;
  g_usb = M5.Power.getVBUSVoltage() > 4000;
  nimu::i2c_unlock();
}

}  // namespace

void setup() {
  setCpuFrequencyMhz(80);  // enough for 200 Hz + Wi-Fi, and cooler (heat shows up as gyro drift)
  auto cfg = M5.config();
  cfg.internal_mic = false;
  cfg.internal_spk = false;
  M5.begin(cfg);
  g_display_on = true;  // M5.begin() left it on: the call below really turns it off
  display_on(false);
  g_boot = uint8_t(esp_random());
  if (M5.BtnA.isPressed()) radio::forget_pairing();  // (held at power-up)
  radio::begin();
  if (!nimu::begin()) {
    display_on(true);
    M5.Display.fillScreen(TFT_RED);
    M5.Display.setCursor(4, 8);
    M5.Display.print("IMU not found");
    return;
  }
  g_batcher.begin(NODE_ID, g_boot, nimu::kGyroDpsLsb, nimu::kAccelGLsb);
  g_boot_ms = millis();
  g_motion.touch(g_boot_ms);
  read_power();
  char host[32];
  ota::hostname(host, sizeof host);
  Serial.printf("node %d %s boot %u\n", NODE_ID, host, unsigned(g_boot));
}

void loop() {
  const uint32_t now = millis();
  nimu::i2c_lock();
  M5.update();
  nimu::i2c_unlock();
  radio::loop(now);

  // samples: calibrate on the first still second, watch for motion, send in batches
  trainlink::ImuSample s;
  while (nimu::pop(s)) {
    float g[3], a[3];
    for (int i = 0; i < 3; i++) {
      g[i] = float(s.g[i]) * nimu::kGyroDpsLsb;
      a[i] = float(s.a[i]) * nimu::kAccelGLsb;
    }
    if (!g_cal.done() && now - g_boot_ms < kCalGiveUpMs) {
      g_cal.add(g, a);
      if (g_cal.done()) g_motion.set_bias(g_cal.bias());
    }
    g_motion.add(now, g, a);
    trainlink::Imu pkt;
    if (!g_batcher.add(s, &pkt)) continue;
    uint8_t buf[trainlink::kMaxPacket];
    const size_t n = trainlink::encode(pkt, buf);
    if (!n || !radio::linked()) continue;  // nobody listening: not a loss worth counting
    if (!radio::send(buf, n)) ++g_dropped;
  }

  if (int32_t(now - g_next_status) >= 0) {
    g_next_status = now + kStatusMs;
    read_power();
    if (g_usb || g_charging) g_motion.touch(now);  // never sleep on the charger
    send_status(now);
  }

  // buttons
  if (M5.BtnA.wasClicked()) {
    g_show_until = now + kShowMs;
    g_motion.touch(now);
  }
  if (M5.BtnA.pressedFor(kOtaHoldMs)) {
    display_on(true);
    ota::run();  // restarts, or returns when OTA is not possible
    g_show_until = 0;
    display_on(false);
    nimu::set_paused(false);
    while (M5.BtnA.isPressed()) {
      M5.update();
      delay(10);
    }
  }
  if (M5.BtnB.pressedFor(kSleepHoldMs)) deep_sleep();
  if (g_show_until) {
    if (int32_t(now - g_show_until) >= 0) {
      g_show_until = 0;
      display_on(false);
    } else {
      display_on(true);
      static uint32_t last = 0;
      if (now - last >= 500) {
        last = now;
        draw_status(now);
      }
    }
  }

  if (g_motion.still(now, kSleepAfterMs)) deep_sleep();
  delay(2);
}
