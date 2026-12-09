#include "knob.h"

#include <algorithm>
#include <cstdlib>

namespace control {

bool Knob::set_range(int lo, int hi) {
  lo = std::max(1, std::min(100, lo));
  hi = std::max(lo, std::min(100, hi));
  if (lo == lo_ && hi == hi_) return false;
  lo_ = lo;
  hi_ = hi;
  return true;
}

void Knob::sync(int speed) {
  const int mag = std::abs(speed);
  const int n = mag == 0 ? 0 : 1 + std::max(0, (mag - lo_ + step_ / 2) / step_);
  const int off = mag == 0 ? 0 : kZeroBand + n;
  zero_ = pos_ - (speed < 0 ? -off : off);
  last_ = speed == 0 ? 0 : (speed < 0 ? -1 : 1) * std::min(hi_, lo_ + (n - 1) * step_);
}

bool Knob::turn(int dir, int* speed) {
  const int max_off = kZeroBand + 1 + (hi_ - lo_ + step_ - 1) / step_;
  pos_ = std::max(zero_ - max_off, std::min(zero_ + max_off, pos_ + dir));
  const int off = pos_ - zero_;
  const int n = std::abs(off) - kZeroBand;
  const int mag = n <= 0 ? 0 : std::min(hi_, lo_ + (n - 1) * step_);
  const int v = off < 0 ? -mag : mag;
  if (v == last_) return false;
  last_ = v;
  *speed = v;
  return true;
}

}  // namespace control
