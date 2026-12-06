#pragma once
#include <cstdint>

namespace control {

// An absolute speed knob (KY-040 detents): speed 0 is always the same physical
// position. A +-2 detent dead zone around it is 0, beyond it `step` % per
// detent, clamped at +-100 so winding further does not move the zero.
class Knob {
 public:
  static constexpr int kZeroBand = 2;
  explicit Knob(int step = 5) : step_(step) {}

  // The knob's current position now means `speed`.
  void sync(int speed);
  // One detent (+1 clockwise, -1 anticlockwise). Returns true and the new
  // speed if it changed.
  bool turn(int dir, int* speed);
  int last() const { return last_; }

 private:
  int step_;
  int pos_ = 0, zero_ = 0, last_ = 0;
};

}  // namespace control
