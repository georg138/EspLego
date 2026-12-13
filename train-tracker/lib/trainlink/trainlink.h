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
// IMU/NODE_STATUS: a train node (StickS3) -> the CoreS3; BEACON: the CoreS3 -> broadcast, so
// nodes find its MAC. The knob controller ignores these (its decode() calls reject them).
enum Type : uint8_t {
  SPEED = 1, HUB_STATUS = 2, HUB_STATUS2 = 3, LIMITS = 4, IMU = 5, NODE_STATUS = 6, BEACON = 7
};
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

// ---- train nodes (a board riding a train, streaming its raw IMU) ----

constexpr int kImuBatch = 8;  // samples per batch; a packet holds this batch and the one before

// One raw IMU reading: the chip's int16 counts and the time since the sample before it.
struct ImuSample {
  int16_t g[3] = {0, 0, 0};  // gyro x y z (counts)
  int16_t a[3] = {0, 0, 0};  // accel x y z (counts)
  uint16_t dt_us = 0;
};

// Node -> CoreS3, ~25 packets/s. Packet seq numbers count batches: this packet carries batch
// `seq` (cur) and batch `seq-1` (prev), so one lost packet loses nothing. A sample's dt_us is
// the time since the sample before it (the first of a batch: since the last of the one before).
// Scale factors travel in the header (dps and g per count): the receiver converts.
struct Imu {
  uint16_t seq = 0;
  uint8_t node = 1;  // 1..kMaxNodes
  uint8_t boot = 0;  // changes when the node restarts (the receiver resyncs)
  float gyro_dps_lsb = 0, accel_g_lsb = 0;
  uint8_t n_prev = 0, n_cur = 0;  // 0..kImuBatch
  ImuSample prev[kImuBatch], cur[kImuBatch];
};
constexpr int kMaxNodes = 4;

// Node -> CoreS3, 1 Hz. Besides health it carries the node's stillness calibration (gyro bias,
// gravity direction at boot), like the "#cal" line of a recording.
struct NodeStatus {
  uint16_t seq = 0;
  uint8_t node = 1, boot = 0;
  uint16_t battery_mv = 0;  // 0 = unknown
  uint16_t rate_hz = 0;     // measured IMU rate
  uint16_t dropped = 0;     // batches not sent (radio busy / queue full), since boot
  uint16_t overflow = 0;    // IMU samples missed (FIFO overflow / read too late), since boot
  bool charging = false;
  bool still = false;       // the node has been standing still (for deep sleep)
  bool cal_valid = false;
  int16_t bias_mdps[3] = {0, 0, 0};  // gyro bias, 0.001 dps
  int16_t up_e4[3] = {0, 0, 0};      // unit gravity "up" vector x 10000
};

// CoreS3 -> broadcast, 1 Hz: "the tracker is here" (nodes take the sender's MAC).
struct Beacon {
  uint16_t seq = 0;
  uint8_t channel = 0;  // its Wi-Fi channel, 0 = unknown
};

size_t encode(const Imu& s, uint8_t* buf);
size_t encode(const NodeStatus& s, uint8_t* buf);
size_t encode(const Beacon& s, uint8_t* buf);
bool decode(const uint8_t* buf, size_t len, Imu* out);
bool decode(const uint8_t* buf, size_t len, NodeStatus* out);
bool decode(const uint8_t* buf, size_t len, Beacon* out);

// A sample converted for the tracker, on the node's own timeline (t_us counts from its first
// sample; samples of lost batches are skipped but their time is kept).
struct ImuOut {
  int64_t t_us = 0;
  float g[3] = {0, 0, 0};  // dps
  float a[3] = {0, 0, 0};  // g
};

// Receiver side of one node: turns Imu packets into the in-order sample stream. Duplicates and
// old packets are dropped by seq, a batch whose packet was lost is taken from the next packet's
// prev, and what no packet carries any more is counted as lost (its time is estimated).
class ImuReassembler {
 public:
  static constexpr size_t kMaxOut = 2 * kImuBatch;
  // Writes up to kMaxOut samples to out, returns how many (0 for a duplicate).
  size_t push(const Imu& p, ImuOut* out);
  void reset() { *this = ImuReassembler(); }
  uint32_t packets() const { return packets_; }
  uint32_t duplicates() const { return dups_; }
  uint32_t recovered() const { return recovered_; }  // batches taken from a later packet's prev
  uint32_t lost() const { return lost_; }            // batches no packet carried
  uint32_t resyncs() const { return resyncs_; }      // node restarts / stream jumps

 private:
  size_t emit(const ImuSample* s, int n, const Imu& p, ImuOut* out);
  bool have_ = false;
  uint8_t boot_ = 0;
  uint16_t last_ = 0;
  int64_t t_us_ = 0;
  float avg_dt_us_ = 5000;
  uint32_t packets_ = 0, dups_ = 0, recovered_ = 0, lost_ = 0, resyncs_ = 0;
};

// Safety timeout on the controller: a hub in AUTO/POWER or capped by the coordinator
// is braked when no Speed for it arrived for this long.
constexpr uint32_t kSilenceMs = 1500;
// How often the coordinator repeats Speed.
constexpr uint32_t kSpeedPeriodMs = 200;
constexpr uint32_t kStatusPeriodMs = 500;

}  // namespace trainlink
