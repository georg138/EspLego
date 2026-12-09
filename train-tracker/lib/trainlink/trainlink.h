#pragma once
#include <cstddef>
#include <cstdint>

// ESP-NOW packets between the CoreS3 (tracker + coordinator) and the knob
// controller (ESP32, drives the hubs over BLE). Pure C++, no radio: both
// firmwares encode/decode with this, host tests cover it.
//
// Wire format: little endian, packed by hand (no struct layout on the air).
//   header: 'E' 'L' version type seq(u16)
namespace trainlink {

constexpr uint8_t kVersion = 1;
constexpr size_t kMaxPacket = 250;  // ESP-NOW v1
constexpr int kMaxHubs = 5;         // hub numbers 1..5

// HUB_STATUS: the first HubStatus layout (8 bytes per hub); HUB_STATUS2 adds
// the hub's min/max power and full-battery voltage (12 bytes per hub). Both
// decode; encode writes HUB_STATUS2.
enum Type : uint8_t { SPEED = 1, HUB_STATUS = 2, HUB_STATUS2 = 3, LIMITS = 4 };
// MANUAL: the knob drives. AUTO: the coordinator sends a request -100..100
// (like a knob: since 2026-12-09 the controller takes it as the power % of
// the full-battery voltage, held within min..max and battery-scaled; older
// controllers mapped 1..100 onto min..max).
// POWER: the coordinator sends the motor power % itself (it maps and scales:
// power_for_request), the controller applies it as is.
enum Mode : uint8_t { MANUAL = 0, AUTO = 1, POWER = 2 };

// Coordinator -> controller: drive one hub. Sent at 5 Hz and on change; the
// controller brakes the hub when these stop coming while it is in AUTO/POWER
// or capped.
struct Speed {
  uint16_t seq = 0;
  uint8_t hub = 1;     // 1..kMaxHubs
  Mode mode = MANUAL;  // MANUAL: the knob drives, only `cap` applies
  int8_t target = 0;   // AUTO: request -100..100; POWER: motor power % -100..100
  uint8_t cap = 100;   // limit on |request| 0..100; 100 = none (not for POWER)
};

// Coordinator -> controller: set a hub's motor min/max power (% of the full
// battery voltage), saved there as if set by a held knob. Sent on change.
struct Limits {
  uint16_t seq = 0;
  uint8_t hub = 1;
  uint8_t min_power = 0, max_power = 100;  // 0..100, min <= max
};

// Controller -> broadcast, one entry per configured hub, 2 Hz.
struct HubState {
  uint8_t hub = 1;
  bool connected = false;
  Mode mode = MANUAL;          // what the controller is doing for this hub now
  bool knob_took_over = false; // was AUTO, a knob turn/press made it MANUAL
  int8_t knob = 0;             // the knob's request -100..100 (power % within min..max)
  int8_t effective = 0;        // the request actually driven (after auto/cap)
  int8_t power = 0;            // motor power % sent to the hub (signed)
  uint16_t battery_mv = 0;     // hub battery, 0 = unknown
  // The motor port's min/max power (% of full_mv, before battery scaling)
  // and the full-battery voltage. max_power 0 = unknown (a HUB_STATUS packet).
  uint8_t min_power = 0, max_power = 0;
  uint16_t full_mv = 0;        // 0 = no battery scaling
};

// The motor power % (signed) for a request -100..100 with the power map
// lo..hi: 0 stays 0, 1..100 linear onto lo..hi.
int power_for(int request, int lo, int hi);
// The hub's battery scaling: pct of the full voltage as PWM % at its battery
// now (up to 100); unchanged without both voltages.
int scaled_power(int pct, uint16_t full_mv, uint16_t battery_mv);
// What the controller would send for a request (min/max mapped, battery
// scaled): the coordinator does this itself in POWER mode.
int power_for_request(int request, const HubState& h);
inline bool has_limits(const HubState& h) { return h.max_power > 0; }

// The voltage at the motor for a power %, as % of a nominal 9 V (so it reads
// like a speed setting): |power| x the hub's battery voltage (9 V when unknown).
constexpr float kNominalMv = 9000;
float motor_level(int power, uint16_t battery_mv);
struct HubStatus {
  uint16_t seq = 0;
  uint8_t n = 0;
  HubState hubs[kMaxHubs];
};

// Encode into buf (at least kMaxPacket bytes); returns the length, 0 on bad input.
size_t encode(const Speed& s, uint8_t* buf);
size_t encode(const HubStatus& s, uint8_t* buf);
size_t encode(const Limits& s, uint8_t* buf);
// The packet's type, or 0 if it is not one of ours (magic/version/length).
uint8_t type_of(const uint8_t* buf, size_t len);
bool decode(const uint8_t* buf, size_t len, Speed* out);
bool decode(const uint8_t* buf, size_t len, HubStatus* out);
bool decode(const uint8_t* buf, size_t len, Limits* out);

// Safety timeout on the controller: a hub in AUTO/POWER or capped by the coordinator
// is braked when no Speed for it arrived for this long.
constexpr uint32_t kSilenceMs = 1500;
// How often the coordinator repeats Speed.
constexpr uint32_t kSpeedPeriodMs = 200;
constexpr uint32_t kStatusPeriodMs = 500;

}  // namespace trainlink
