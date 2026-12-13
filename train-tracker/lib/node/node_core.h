#pragma once
#include <cstdint>

#include "trainlink.h"

// The pure parts of the train node (StickS3 on a train): batching samples into Imu packets,
// the stillness calibration at boot and the "has it been standing still" clock for deep sleep.
// No hardware here, so host tests cover them.
namespace node {

// Collects raw samples into batches of trainlink::kImuBatch. Every completed batch yields one
// packet: that batch as `cur` and the one before as `prev` (the receiver then loses nothing
// when one packet is lost).
class ImuBatcher {
 public:
  void begin(uint8_t node, uint8_t boot, float gyro_dps_lsb, float accel_g_lsb);
  // True when `s` completed a batch; *pkt is then the packet to send.
  bool add(const trainlink::ImuSample& s, trainlink::Imu* pkt);
  uint16_t batches() const { return seq_; }  // batches completed (the next packet's seq)

 private:
  trainlink::Imu head_;  // node, boot, scales
  trainlink::ImuSample cur_[trainlink::kImuBatch], prev_[trainlink::kImuBatch];
  int n_cur_ = 0, n_prev_ = 0;
  uint16_t seq_ = 0;
};

// Gyro bias and gravity direction from a stretch of stillness, like YawFilter's calibration
// (the same limits): one window of samples that is still enough (accel and gyro steady, the
// gyro mean small) gives the result, otherwise the next window is tried. Feed raw readings in
// dps and g.
class StillCal {
 public:
  explicit StillCal(int window = 200) : window_(window) {}
  void add(const float g[3], const float a[3]);
  bool done() const { return done_; }
  const float* bias() const { return bias_; }  // dps
  const float* up() const { return up_; }      // unit vector
  float progress() const { return done_ ? 1.0f : float(n_) / float(window_); }
  int rejected() const { return rejected_; }   // windows that were not still

 private:
  int window_;
  int n_ = 0;
  double sg_[3] = {}, sg2_ = 0, sa_[3] = {}, sm_ = 0, sm2_ = 0;
  bool done_ = false;
  float bias_[3] = {}, up_[3] = {0, 0, 1};
  int rejected_ = 0;
};

// Standing still for how long, for deep sleep: any gyro rate above the bias by `gyro_dps`, or
// accel magnitude off 1 g by `accel_g` (a parked train with idle motors is far below both, a
// moving one vibrates far above) is motion.
class MotionWatch {
 public:
  void set_bias(const float b[3]) { for (int i = 0; i < 3; i++) bias_[i] = b[i]; }
  // t_ms: any monotonic clock.
  void add(uint32_t t_ms, const float g[3], const float a[3]);
  uint32_t still_ms(uint32_t now_ms) const { return now_ms - last_motion_ms_; }
  bool still(uint32_t now_ms, uint32_t min_ms) const { return still_ms(now_ms) >= min_ms; }
  void touch(uint32_t t_ms) { last_motion_ms_ = t_ms; }  // a button press, charger, OTA...

 private:
  float bias_[3] = {};
  uint32_t last_motion_ms_ = 0;
};

// Quantises a reading to the chip's counts (the inverse of what the receiver multiplies by).
int16_t to_counts(float v, float lsb);

}  // namespace node
