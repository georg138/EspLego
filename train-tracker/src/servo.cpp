#include "servo.h"

#include <M5Unified.h>

#include <algorithm>

#include "app.h"

namespace servo {
namespace {

constexpr int kChannel = 4;      // LEDC channel; nothing else here uses LEDC
constexpr int kFreq = 50;
// The ESP32-S3's LEDC timers are 14 bit at most (classic ESP32: 20); 16 makes
// ledcSetup() fail silently. 14 bit at 50 Hz = 1.2 us steps.
constexpr int kBits = 14;
constexpr uint32_t kPeriodUs = 1000000 / kFreq;
constexpr uint32_t kIdleOffMs = 1000;
constexpr float kSweepDegPerS = 90.0f;

int g_pin = -1, g_pin2 = -1;
float g_angle = 90;
bool g_powered = false;
uint32_t g_last_move = 0;
int g_sweep_phase = 0;  // 0 off, 1 going to 0, 2 up to 180, 3 back to 0
uint32_t g_sweep_ms = 0;

void write_us(int us) {
  if (g_pin < 0) return;
  ledcWrite(kChannel, uint32_t(us) * ((1u << kBits) - 1) / kPeriodUs);
  g_powered = true;
  g_last_move = millis();
}

void command(float deg) {
  g_angle = std::max(0.0f, std::min(180.0f, deg));
  const int lo = g_settings.servo_min_us, hi = g_settings.servo_max_us;
  write_us(lo + int((hi - lo) * g_angle / 180.0f + 0.5f));
}

}  // namespace

void begin() {
  // The Grove-to-servo adapter carries the signal on the yellow line =
  // Port B "out" (GPIO9 on the CoreS3); the white line (GPIO8) stays free.
  g_pin = M5.getPin(m5::pin_name_t::port_b_out);
  g_pin2 = -1;
  if (g_pin < 0) return;
  if (ledcSetup(kChannel, kFreq, kBits) == 0) {
    Serial.println("servo: LEDC setup failed");
    g_pin = -1;
    return;
  }
  ledcAttachPin(g_pin, kChannel);
  if (g_pin2 >= 0) ledcAttachPin(g_pin2, kChannel);
  ledcWrite(kChannel, 0);  // no pulses until the first move
  Serial.printf("servo: Port B signal (yellow) GPIO%d\n", g_pin);
}

void set_angle(float deg) {
  g_sweep_phase = 0;
  command(deg);
}

void sweep() {
  g_sweep_phase = 1;
  g_sweep_ms = millis();
}

bool sweeping() { return g_sweep_phase != 0; }
float angle() { return g_angle; }
int pin() { return g_pin; }
int pin2() { return g_pin2; }
bool powered() { return g_powered; }

void loop() {
  const uint32_t now = millis();
  if (g_sweep_phase) {
    const float step = kSweepDegPerS * (now - g_sweep_ms) / 1000.0f;
    g_sweep_ms = now;
    float a = g_angle;
    if (g_sweep_phase == 2) {
      a += step;
      if (a >= 180) { a = 180; g_sweep_phase = 3; }
    } else {
      a -= step;
      if (a <= 0) {
        a = 0;
        g_sweep_phase = g_sweep_phase == 1 ? 2 : 0;
      }
    }
    command(a);
  } else if (g_powered && now - g_last_move > kIdleOffMs) {
    ledcWrite(kChannel, 0);
    g_powered = false;
  }
}

}  // namespace servo
