#include "port.h"

#include "trainlink.h"

#include <algorithm>
#include <cstdlib>

namespace control {

void Port::configure(bool light, uint8_t min_power, uint8_t max_power) {
  light_ = light;
  min_ = def_min_ = std::min<uint8_t>(100, min_power);
  max_ = def_max_ = std::min<uint8_t>(100, max_power);
}

void Port::out(int8_t power) {
  last_power_ = power;
  if (send) send(power);
}

void Port::apply_light() {
  const int32_t p = override_ >= 0 ? override_ : (request_ != 0 ? 100 : 0);
  state_ = p;
  out(int8_t(p));
}

int8_t Port::mapped(int32_t r) const {
  return int8_t(trainlink::power_for(int(r), power_lo(), power_hi()));
}

int Port::power_lo() const { return light_ ? 0 : int(scaled(min_)); }
int Port::power_hi() const { return light_ ? 0 : std::max(power_lo(), int(scaled(max_))); }

void Port::control(int32_t r) {
  r = std::max<int32_t>(-100, std::min<int32_t>(100, r));
  request_ = r;
  if (light_) {
    apply_light();
    return;
  }
  previewing_ = false;
  raw_ = false;
  state_ = r;
  out(mapped(r));
}

void Port::control_power(int32_t p) {
  p = std::max<int32_t>(-100, std::min<int32_t>(100, p));
  if (light_) {
    control(p);
    return;
  }
  // the request it stands for: the inverse of the map
  const int lo = power_lo(), hi = power_hi(), mag = std::abs(int(p));
  int r = 0;
  if (mag > 0)
    r = hi > lo ? std::max(1, std::min(100, 1 + ((mag - lo) * 99 + (hi - lo) / 2) / (hi - lo))) : 1;
  request_ = state_ = p < 0 ? -r : r;
  previewing_ = false;
  raw_ = true;
  raw_power_ = p;
  out(int8_t(p));
}

void Port::brake() {
  previewing_ = false;
  if (light_) {
    control(0);
    return;
  }
  request_ = state_ = 0;  // so refresh() doesn't restart it
  raw_ = false;
  out(kBrake);
}

void Port::reset() {
  previewing_ = false;
  override_ = -1;
  request_ = state_ = 0;
  last_power_ = 0;
  raw_ = false;
}

void Port::refresh() {
  if (light_ || previewing_ || raw_ || request_ == 0) return;
  const int8_t p = mapped(request_);
  if (p != last_power_) out(p);
}

void Port::preview_power(uint8_t pct) {
  if (light_) return;
  previewing_ = true;
  const int32_t p = std::min<int32_t>(100, scaled(pct));
  out(int8_t(request_ < 0 ? -p : p));
}

void Port::end_preview() {
  if (!previewing_) return;
  previewing_ = false;
  if (raw_) control_power(raw_power_);
  else out(request_ == 0 ? kBrake : mapped(request_));
}

void Port::set_light_override(int v) {
  if (!light_) return;
  override_ = v < 0 ? -1 : std::min(100, v);
  apply_light();
}

bool Port::set_power_limits(int lo, int hi) {
  const uint8_t a = uint8_t(std::max(0, std::min(100, lo)));
  const uint8_t b = uint8_t(std::max(0, std::min(100, hi)));
  const bool changed = a != min_ || b != max_;
  min_ = a;
  max_ = b;
  refresh();
  return changed;
}

}  // namespace control
