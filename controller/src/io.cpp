#include "io.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_sleep.h>

#include <algorithm>

#include "config.h"

namespace io {
namespace {

struct Enc {
  uint8_t a, b;
  volatile uint8_t state;
  volatile int8_t acc;
  volatile int32_t steps;
};
Enc g_enc[4];
portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;

// Quadrature: +-1 per valid transition (prev<<2 | now); a detent of the KY-040
// is half a cycle, so one step per 2 transitions (ESPHome resolution 2).
constexpr int8_t kTable[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void IRAM_ATTR isr(void* arg) {
  Enc& e = *static_cast<Enc*>(arg);
  const uint8_t now = uint8_t((gpio_get_level(gpio_num_t(e.a)) << 1) | gpio_get_level(gpio_num_t(e.b)));
  portENTER_CRITICAL_ISR(&g_mux);
  e.acc += kTable[(e.state << 2) | now];
  e.state = now;
  if (e.acc >= 2) {
    e.steps++;
    e.acc -= 2;
  } else if (e.acc <= -2) {
    e.steps--;
    e.acc += 2;
  }
  portEXIT_CRITICAL_ISR(&g_mux);
}

float g_batt[5];
int g_batt_n = 0;
float g_batt_v = -1;
uint32_t g_batt_next = 0;

}  // namespace

void begin() {
  for (int k = 0; k < 4; k++) {
    const auto& p = cfg::kKnobs[k];
    // the KY-040's own resistors pull the lines down (active-high wiring)
    pinMode(p.clk, INPUT);
    pinMode(p.dt, INPUT);
    pinMode(p.sw, INPUT);
    Enc& e = g_enc[k];
    e.a = p.clk;
    e.b = p.dt;
    e.state = uint8_t((digitalRead(p.clk) << 1) | digitalRead(p.dt));
    e.acc = 0;
    e.steps = 0;
    attachInterruptArg(p.clk, isr, &e, CHANGE);
    attachInterruptArg(p.dt, isr, &e, CHANGE);
  }
  pinMode(cfg::kCoupleButton, INPUT_PULLUP);
  pinMode(cfg::kStopButton, INPUT_PULLUP);
  for (uint8_t pin : cfg::kHubLed) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  pinMode(cfg::kLedGreen, OUTPUT);
  pinMode(cfg::kLedRed, OUTPUT);
  digitalWrite(cfg::kLedGreen, HIGH);  // active low: off
  digitalWrite(cfg::kLedRed, HIGH);
  analogSetPinAttenuation(cfg::kBatteryAdc, ADC_11db);
}

int take_steps(int k) {
  portENTER_CRITICAL(&g_mux);
  const int32_t s = g_enc[k].steps;
  g_enc[k].steps = 0;
  portEXIT_CRITICAL(&g_mux);
  return cfg::kKnobReverse ? -s : s;
}

bool knob_pressed(int k) { return digitalRead(cfg::kKnobs[k].sw) == HIGH; }
bool couple_pressed() { return digitalRead(cfg::kCoupleButton) == LOW; }
bool stop_pressed() { return digitalRead(cfg::kStopButton) == LOW; }

void leds(bool green, bool red, const bool hub[4]) {
  digitalWrite(cfg::kLedGreen, green ? LOW : HIGH);
  digitalWrite(cfg::kLedRed, red ? LOW : HIGH);
  for (int i = 0; i < 4; i++) digitalWrite(cfg::kHubLed[i], hub[i] ? HIGH : LOW);
}

float battery_v() { return g_batt_v; }

void loop(uint32_t now) {
  if (int32_t(now - g_batt_next) < 0) return;
  g_batt_next = now + 10000;
  // x2: the 100k/100k divider
  const float v = analogReadMilliVolts(cfg::kBatteryAdc) * 2.0f / 1000.0f;
  if (g_batt_n < 5) {
    g_batt[g_batt_n++] = v;
  } else {
    std::rotate(g_batt, g_batt + 1, g_batt + 5);
    g_batt[4] = v;
  }
  float s[5];
  std::copy(g_batt, g_batt + g_batt_n, s);
  std::sort(s, s + g_batt_n);
  g_batt_v = s[g_batt_n / 2];
}

void deep_sleep() {
  bool none[4] = {};
  leds(false, false, none);
  uint64_t mask = 0;
  for (const auto& p : cfg::kKnobs)
    mask |= (1ULL << p.clk) | (1ULL << p.dt) | (1ULL << p.sw);
  // Any knob line going high (a turn or a press) wakes the board; the knob's
  // own pull-downs hold them low meanwhile.
  esp_sleep_enable_ext1_wakeup(mask, ESP_EXT1_WAKEUP_ANY_HIGH);
  Serial.println("sleep");
  Serial.flush();
  esp_deep_sleep_start();
}

}  // namespace io
