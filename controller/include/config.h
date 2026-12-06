#pragma once
#include <cstdint>

#include "secrets.h"  // see secrets.h.example

// Board config: the D1 mini ESP32 knob controller (docs/gpio_pinout.md) and the
// hubs it drives (as in esphome/train-controller-dev.yaml).
namespace cfg {

struct Hub {
  const char* name;
  const char* mac;   // "" = not used
  uint16_t full_mv;  // full-battery voltage: max power is a share of it
  uint8_t min_a, max_a;
  bool light_b;      // port B is a Powered Up light
  bool duplo;        // Duplo Train Base: speedometer + stall reset
};

constexpr Hub kHubs[5] = {
    {"Hub 1", HUB1_MAC, 4500, 50, 70, true, true},   // Duplo Train Base (3 cells)
    {"Hub 2", HUB2_MAC, 9000, 10, 70, true, false},  // Powered Up Train Hub, 6x AA
    {"Hub 3", HUB3_MAC, 9000, 10, 70, true, false},
    {"Hub 4", HUB4_MAC, 9000, 10, 70, true, false},
    {"Hub 5", HUB5_MAC, 9000, 10, 70, true, false},  // alternative to hub 1
};

// KY-040 knobs, wired active-high (module + to GND, GND to 3.3 V): lines idle
// low; all 12 are RTC pins and wake the board (EXT1 ANY_HIGH).
struct KnobPins {
  uint8_t clk, dt, sw;
};
constexpr KnobPins kKnobs[4] = {{32, 25, 39}, {35, 33, 34}, {27, 26, 14}, {13, 4, 15}};
// Flip if a knob counts the wrong way round.
constexpr bool kKnobReverse = false;

constexpr uint8_t kHubLed[4] = {22, 21, 17, 16};  // active high; hub 5 shares hub 1's
constexpr uint8_t kLedGreen = 23;                 // dual-colour, common anode: active low
constexpr uint8_t kLedRed = 5;
constexpr uint8_t kCoupleButton = 18;  // to GND, internal pull-up
constexpr uint8_t kStopButton = 19;
constexpr uint8_t kBatteryAdc = 36;    // 100k/100k divider from VIN
constexpr float kBatteryLowV = 4.4f;   // 4x AA alkaline

constexpr const char* kHostname = "esplego-controller";

}  // namespace cfg
