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

// HUB_STATUS: the first HubStatus layout (8 bytes per hub, no power map);
// HUB_STATUS2 adds the power map (10 bytes per hub). Both decode; encode
// writes HUB_STATUS2.
enum Type : uint8_t { SPEED = 1, HUB_STATUS = 2, HUB_STATUS2 = 3 };
enum Mode : uint8_t { MANUAL = 0, AUTO = 1 };

// Coordinator -> controller: drive one hub. Sent at 5 Hz and on change; the
// controller brakes the hub when these stop coming while it is in AUTO or
// capped.
struct Speed {
  uint16_t seq = 0;
  uint8_t hub = 1;     // 1..kMaxHubs
  Mode mode = MANUAL;  // MANUAL: the knob drives, only `cap` applies
  int8_t target = 0;   // AUTO: requested speed -100..100 (like a knob)
  uint8_t cap = 100;   // limit on |speed| 0..100; 100 = none
};

// Controller -> broadcast, one entry per configured hub, 2 Hz.
struct HubState {
  uint8_t hub = 1;
  bool connected = false;
  Mode mode = MANUAL;          // what the controller is doing for this hub now
  bool knob_took_over = false; // was AUTO, a knob turn/press made it MANUAL
  int8_t knob = 0;             // the knob's request -100..100
  int8_t effective = 0;        // the request actually driven (after auto/cap)
  int8_t power = 0;            // motor power % sent to the hub (signed)
  uint16_t battery_mv = 0;     // hub battery, 0 = unknown
  // The motor's power map now (port A, battery scaling included): request 1
  // gives power_lo %, request 100 power_hi %, linear between (power_for).
  // 0/0 = unknown (a HUB_STATUS packet).
  uint8_t power_lo = 0;
  uint8_t power_hi = 0;
};

// The motor power % (signed) the controller sends for a request -100..100
// with the power map lo..hi: 0 stays 0, 1..100 linear onto lo..hi.
int power_for(int request, int lo, int hi);

// The voltage at the motor for a request, as % of a nominal 9 V (so it reads
// like a speed setting): |power_for| x the hub's battery voltage (9 V when
// unknown). Negative when the power map is unknown (an old controller).
constexpr float kNominalMv = 9000;
float motor_level(int request, const HubState& h);
struct HubStatus {
  uint16_t seq = 0;
  uint8_t n = 0;
  HubState hubs[kMaxHubs];
};

// Encode into buf (at least kMaxPacket bytes); returns the length, 0 on bad input.
size_t encode(const Speed& s, uint8_t* buf);
size_t encode(const HubStatus& s, uint8_t* buf);
// The packet's type, or 0 if it is not one of ours (magic/version/length).
uint8_t type_of(const uint8_t* buf, size_t len);
bool decode(const uint8_t* buf, size_t len, Speed* out);
bool decode(const uint8_t* buf, size_t len, HubStatus* out);

// Safety timeout on the controller: a hub in AUTO or capped by the coordinator
// is braked when no Speed for it arrived for this long.
constexpr uint32_t kSilenceMs = 1500;
// How often the coordinator repeats Speed.
constexpr uint32_t kSpeedPeriodMs = 200;
constexpr uint32_t kStatusPeriodMs = 500;

}  // namespace trainlink
