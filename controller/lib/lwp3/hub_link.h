#pragma once
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

#include "lwp3_protocol.h"

namespace lwp3 {

// The protocol side of one connected LWP3 hub, without any BLE: the transport
// hands it notifications and connect/disconnect, it hands back bytes to write.
// Single-threaded (the firmware feeds it from its main loop).
//  - Hub Attached I/O: which ports have a device.
//  - Motor commands are re-sent until the hub confirms them (Port Output
//    Command Feedback), once the hub has shown it sends feedback at all.
//  - The battery voltage sensor (io type 0x0014): scaled_power() holds a
//    motor at a fixed share of the full-battery voltage as it drains.
//  - Battery % (hub property) and, optionally, the Duplo speedometer.
class HubLink {
 public:
  static constexpr uint8_t kMotorPorts = 4;
  static constexpr uint8_t kMaxPortIds = 64;
  static constexpr uint32_t kRetryMs = 300;
  static constexpr uint8_t kMaxRetries = 3;

  using Writer = std::function<void(const uint8_t* data, size_t len)>;

  void set_writer(Writer w) { write_ = std::move(w); }
  void set_battery_full_mv(uint16_t mv) { full_mv_ = mv; }
  void set_speedometer(bool on) { speedometer_ = on; }

  // GATT ready (notifications subscribed).
  void on_ready();
  void on_disconnected();
  void on_notify(const uint8_t* data, size_t len);
  // Re-sends unconfirmed motor commands.
  void loop(uint32_t now_ms);

  // Sends motor power (-100..100, or MOTOR_POWER_BRAKE). False if not ready or
  // nothing is attached on that port.
  bool set_motor_power(uint8_t port, int8_t power, uint32_t now_ms);
  // Power (PWM %) giving `pct` % of the full-battery voltage now (<= 100).
  int32_t scaled_power(uint8_t pct) const;

  bool ready() const { return ready_; }
  bool attached(uint8_t port) const { return port < kMaxPortIds && ((attached_ >> port) & 1); }
  int battery_pct() const { return battery_pct_; }  // -1 unknown
  float voltage_mv() const { return voltage_mv_; }  // NAN unknown
  // Diagnostics: the voltage sensor's port (0xFF none) and scale (0 unknown).
  uint8_t voltage_port() const { return voltage_port_; }
  float voltage_raw_max() const { return raw_max_; }
  float voltage_si_max() const { return si_max_; }
  bool speed_valid() const { return speed_valid_; }
  int16_t speed() const { return speed_; }

  // A motor port's device attached or detached (and all on disconnect).
  std::function<void(uint8_t port, bool attached)> on_port;
  // The speedometer reported a value.
  std::function<void(int16_t speed)> on_speed;
  // Scaled power changed (the voltage moved): running motors re-map.
  std::function<void()> on_scale;

 private:
  void write(const std::vector<uint8_t>& m);
  bool command(uint8_t port, const std::vector<uint8_t>& m);
  void send_pending(uint8_t port, uint32_t now_ms);
  void handle_feedback(const uint8_t* d, size_t n);
  void handle_voltage(const uint8_t* p, size_t n);
  void setup_inputs();  // voltage sensor and speedometer subscriptions (once ready)

  Writer write_;
  bool ready_ = false;
  bool speedometer_ = false;
  uint64_t attached_ = 0;
  struct Pending {
    std::vector<uint8_t> payload;  // empty = nothing pending
    uint32_t sent_ms = 0;
    uint8_t unacked = 0;
    uint8_t retries = 0;
  };
  std::array<Pending, kMotorPorts> pending_{};
  bool feedback_seen_ = false;
  uint16_t full_mv_ = 0;
  uint8_t voltage_port_ = 0xFF;
  float raw_max_ = 0, si_max_ = 0;
  static constexpr int kVoltTries = 10;
  int volt_tries_ = 0;
  uint32_t volt_next_ms_ = 0;
  float voltage_mv_ = NAN;  // smoothed
  float cap_mv_ = NAN;      // used by scaled_power(), moved in >= 50 mV steps
  int battery_pct_ = -1;
  bool speed_valid_ = false;
  int16_t speed_ = 0;
};

}  // namespace lwp3
