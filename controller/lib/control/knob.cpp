#include "knob.h"

#include <algorithm>
#include <cstdlib>

namespace control {

void Knob::sync(int speed) {
  const int off = speed == 0 ? 0
                             : (speed > 0 ? 1 : -1) *
                                   (kZeroBand + (std::abs(speed) + step_ / 2) / step_);
  zero_ = pos_ - off;
  last_ = speed;
}

bool Knob::turn(int dir, int* speed) {
  const int max_off = kZeroBand + (100 + step_ - 1) / step_;
  pos_ = std::max(zero_ - max_off, std::min(zero_ + max_off, pos_ + dir));
  const int off = pos_ - zero_;
  const int mag = std::abs(off) <= kZeroBand ? 0 : std::min(100, (std::abs(off) - kZeroBand) * step_);
  const int v = off < 0 ? -mag : mag;
  if (v == last_) return false;
  last_ = v;
  *speed = v;
  return true;
}

}  // namespace control
