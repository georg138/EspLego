#include "hub_link.h"

#include <algorithm>

namespace lwp3 {

void HubLink::write(const std::vector<uint8_t>& m) {
  if (ready_ && write_) write_(m.data(), m.size());
}

bool HubLink::command(uint8_t port, const std::vector<uint8_t>& m) {
  if (!ready_ || !attached(port)) return false;
  write(m);
  return true;
}

void HubLink::on_ready() {
  ready_ = true;
  write(encode_hub_property_enable_updates(HUB_PROP_BATTERY_VOLTAGE));
  // The hub announces its ports as soon as notifications are on, which can be
  // before we are ready to write: set up the sensors that attached meanwhile.
  setup_inputs();
}

void HubLink::setup_inputs() {
  if (!ready_) return;
  // Battery voltage sensor: learn its scale, then subscribe (delta 40 raw is
  // about 0.1 V on the Train Hub).
  if (voltage_port_ != 0xFF) {
    write(encode_port_mode_information_request(voltage_port_, 0, MODE_INFO_RAW));
    write(encode_port_mode_information_request(voltage_port_, 0, MODE_INFO_SI));
    write(encode_port_input_format_setup(voltage_port_, 0, true, 40));
  }
  if (speedometer_ && attached(DUPLO_PORT_SPEEDOMETER))
    command(DUPLO_PORT_SPEEDOMETER,
            encode_port_input_format_setup(DUPLO_PORT_SPEEDOMETER, MODE_SPEEDOMETER_SPEED, true));
}

void HubLink::on_disconnected() {
  const uint64_t was = attached_;
  ready_ = false;
  attached_ = 0;
  pending_ = {};
  feedback_seen_ = false;
  voltage_port_ = 0xFF;
  raw_max_ = si_max_ = 0;
  volt_tries_ = 0;
  volt_next_ms_ = 0;
  voltage_mv_ = cap_mv_ = NAN;
  battery_pct_ = -1;
  speed_valid_ = false;
  speed_ = 0;
  if (on_port)
    for (uint8_t p = 0; p < kMotorPorts; p++)
      if ((was >> p) & 1) on_port(p, false);
}

void HubLink::on_notify(const uint8_t* d, size_t n) {
  switch (message_type(d, n)) {
    case MSG_TYPE_PORT_VALUE_SINGLE: {
      PortValueEvent e;
      if (!decode_port_value_single(d, n, e)) return;
      if (e.port == voltage_port_) handle_voltage(e.payload, e.payload_len);
      if (speedometer_ && e.port == DUPLO_PORT_SPEEDOMETER && e.payload_len >= 1) {
        speed_ = e.payload_len == 1 ? int8_t(e.payload[0])
                                    : int16_t(e.payload[0] | (e.payload[1] << 8));
        speed_valid_ = true;
        if (on_speed) on_speed(speed_);
      }
      return;
    }
    case MSG_TYPE_HUB_PROPERTIES: {
      HubPropertyUpdate u;
      if (decode_hub_property_update(d, n, u) && u.property == HUB_PROP_BATTERY_VOLTAGE &&
          u.payload_len >= 1)
        battery_pct_ = u.payload[0];
      return;
    }
    case MSG_TYPE_PORT_OUTPUT_COMMAND_FEEDBACK:
      handle_feedback(d, n);
      return;
    case MSG_TYPE_PORT_MODE_INFORMATION: {
      PortModeRange r;
      if (decode_port_mode_range(d, n, r) && r.port == voltage_port_ && r.mode == 0) {
        if (r.info_type == MODE_INFO_RAW) raw_max_ = r.max;
        else si_max_ = r.max;
      }
      return;
    }
    default:
      break;
  }
  HubAttachedIoEvent io;
  if (!decode_hub_attached_io(d, n, io) || io.port >= kMaxPortIds) return;
  if (io.attached) attached_ |= uint64_t{1} << io.port;
  else attached_ &= ~(uint64_t{1} << io.port);
  if (io.attached) {
    if (io.io_type_id == IO_TYPE_VOLTAGE && full_mv_ > 0) voltage_port_ = io.port;
    if (io.io_type_id == IO_TYPE_VOLTAGE || io.port == DUPLO_PORT_SPEEDOMETER) setup_inputs();
  } else {
    if (io.port < kMotorPorts) pending_[io.port] = {};
    if (io.port == voltage_port_) {
      voltage_port_ = 0xFF;
      voltage_mv_ = cap_mv_ = NAN;
    }
    if (speedometer_ && io.port == DUPLO_PORT_SPEEDOMETER) speed_valid_ = false;
  }
  if (io.port < kMotorPorts && on_port) on_port(io.port, io.attached);
}

bool HubLink::set_motor_power(uint8_t port, int8_t power, uint32_t now_ms) {
  if (port >= kMotorPorts) return command(port, encode_motor_power(port, power));
  // A newer command replaces an unconfirmed older one: only the latest matters.
  Pending& c = pending_[port];
  c.payload = encode_motor_power(port, power);
  c.retries = 0;
  send_pending(port, now_ms);
  return !c.payload.empty();
}

void HubLink::send_pending(uint8_t port, uint32_t now_ms) {
  Pending& c = pending_[port];
  if (!command(port, c.payload)) {
    c = {};
    return;
  }
  c.sent_ms = now_ms;
  c.unacked++;
}

void HubLink::loop(uint32_t now_ms) {
  // The voltage sensor set up but no value yet: ask again (the setup writes
  // go without response and can be lost), every 2 s, 10 times.
  if (ready_ && voltage_port_ != 0xFF && std::isnan(voltage_mv_) && volt_tries_ < kVoltTries &&
      int32_t(now_ms - volt_next_ms_) >= 0) {
    if (volt_next_ms_ != 0) {
      volt_tries_++;
      setup_inputs();
    }
    volt_next_ms_ = now_ms + 2000;
    if (volt_next_ms_ == 0) volt_next_ms_ = 1;
  }
  // Retries only once the hub has sent any feedback, so a hub that never
  // does is not flooded with re-sends.
  if (!ready_ || !feedback_seen_) return;
  for (uint8_t p = 0; p < kMotorPorts; p++) {
    Pending& c = pending_[p];
    if (c.payload.empty() || now_ms - c.sent_ms < kRetryMs) continue;
    if (c.retries >= kMaxRetries) {
      c = {};
      continue;
    }
    c.retries++;
    c.unacked = 0;  // earlier sends count as lost; a late feedback is still accepted
    send_pending(p, now_ms);
  }
}

void HubLink::handle_feedback(const uint8_t* d, size_t n) {
  std::vector<OutputCommandFeedback> fb;
  if (!decode_output_command_feedback(d, n, fb)) return;
  feedback_seen_ = true;
  for (const auto& f : fb) {
    if (f.port >= kMotorPorts || !(f.flags & (FEEDBACK_COMPLETED | FEEDBACK_DISCARDED))) continue;
    Pending& c = pending_[f.port];
    if (c.unacked > 0) c.unacked--;
    if (c.unacked == 0) c = {};
  }
}

void HubLink::handle_voltage(const uint8_t* p, size_t n) {
  if (n < 2 || raw_max_ <= 0 || si_max_ <= 0) return;  // scale not known yet
  const int16_t raw = int16_t(p[0] | (p[1] << 8));
  const float mv = raw * si_max_ / raw_max_;
  // Smoothed, so the sag under motor load doesn't make the cap oscillate.
  voltage_mv_ = std::isnan(voltage_mv_) ? mv : voltage_mv_ + 0.2f * (mv - voltage_mv_);
  if (!std::isnan(cap_mv_) && std::fabs(voltage_mv_ - cap_mv_) < 50) return;
  cap_mv_ = voltage_mv_;
  if (on_scale) on_scale();
}

int32_t HubLink::scaled_power(uint8_t pct) const {
  if (full_mv_ == 0 || std::isnan(cap_mv_) || cap_mv_ <= 0) return pct;
  return std::min<int32_t>(100, std::lround(pct * float(full_mv_) / cap_mv_));
}

}  // namespace lwp3
