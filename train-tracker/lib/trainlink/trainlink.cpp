#include "trainlink.h"

#include <cmath>
#include <cstring>

namespace trainlink {
namespace {

constexpr size_t kHeader = 6;
constexpr size_t kSpeedLen = kHeader + 4;
constexpr size_t kStateLen = 8;   // HUB_STATUS
constexpr size_t kState2Len = 12; // HUB_STATUS2
constexpr size_t kLimitsLen = kHeader + 3;
constexpr size_t kImuHead = kHeader + 13;  // node boot n_prev n_cur gyro(f32) accel(f32)
constexpr size_t kImuSampleLen = 14;
constexpr size_t kStatusLen = kHeader + 11 + 12;
constexpr size_t kBeaconLen = kHeader + 1;

void header(uint8_t* b, Type t, uint16_t seq) {
  b[0] = 'E';
  b[1] = 'L';
  b[2] = kVersion;
  b[3] = t;
  b[4] = uint8_t(seq);
  b[5] = uint8_t(seq >> 8);
}
uint16_t seq_of(const uint8_t* b) { return uint16_t(b[4] | (b[5] << 8)); }
void put_f32(uint8_t* b, float f) {
  uint32_t u;
  memcpy(&u, &f, 4);
  for (int i = 0; i < 4; i++) b[i] = uint8_t(u >> (8 * i));
}
float get_f32(const uint8_t* b) {
  const uint32_t u = uint32_t(b[0]) | uint32_t(b[1]) << 8 | uint32_t(b[2]) << 16 | uint32_t(b[3]) << 24;
  float f;
  memcpy(&f, &u, 4);
  return f;
}
void put_i16(uint8_t* b, int16_t v) {
  b[0] = uint8_t(v);
  b[1] = uint8_t(uint16_t(v) >> 8);
}
int16_t get_i16(const uint8_t* b) { return int16_t(uint16_t(b[0] | (b[1] << 8))); }
bool scale_ok(float f) { return std::isfinite(f) && f > 0 && f < 1000; }
bool speed_ok(int v) { return v >= -100 && v <= 100; }

}  // namespace

size_t encode(const Speed& s, uint8_t* b) {
  if (s.hub < 1 || s.hub > kMaxHubs || s.mode > POWER || !speed_ok(s.target) || s.cap > 100)
    return 0;
  header(b, SPEED, s.seq);
  b[6] = s.hub;
  b[7] = s.mode;
  b[8] = uint8_t(s.target);
  b[9] = s.cap;
  return kSpeedLen;
}

size_t encode(const HubStatus& s, uint8_t* b) {
  if (s.n > kMaxHubs) return 0;
  header(b, HUB_STATUS2, s.seq);
  b[6] = s.n;
  size_t p = kHeader + 1;
  for (int i = 0; i < s.n; i++) {
    const HubState& h = s.hubs[i];
    if (h.hub < 1 || h.hub > kMaxHubs || h.mode > POWER) return 0;
    b[p++] = h.hub;
    b[p++] = uint8_t((h.connected ? 1 : 0) | (h.knob_took_over ? 2 : 0) | (h.mode << 2));
    b[p++] = uint8_t(h.knob);
    b[p++] = uint8_t(h.effective);
    b[p++] = uint8_t(h.power);
    b[p++] = uint8_t(h.battery_mv);
    b[p++] = uint8_t(h.battery_mv >> 8);
    b[p++] = 0;  // reserved
    b[p++] = h.min_power;
    b[p++] = h.max_power;
    b[p++] = uint8_t(h.full_mv);
    b[p++] = uint8_t(h.full_mv >> 8);
  }
  return p;
}

size_t encode(const Limits& s, uint8_t* b) {
  if (s.hub < 1 || s.hub > kMaxHubs || s.min_power > s.max_power || s.max_power > 100) return 0;
  header(b, LIMITS, s.seq);
  b[6] = s.hub;
  b[7] = s.min_power;
  b[8] = s.max_power;
  return kLimitsLen;
}

uint8_t type_of(const uint8_t* b, size_t len) {
  if (len < kHeader || b[0] != 'E' || b[1] != 'L' || b[2] != kVersion) return 0;
  if (b[3] == SPEED && len == kSpeedLen) return SPEED;
  if (b[3] == LIMITS && len == kLimitsLen) return LIMITS;
  if (b[3] == IMU && len >= kImuHead && b[9] <= kImuBatch && b[10] <= kImuBatch &&
      len == kImuHead + kImuSampleLen * size_t(b[9] + b[10]))
    return IMU;
  if (b[3] == NODE_STATUS && len == kStatusLen) return NODE_STATUS;
  if (b[3] == BEACON && len == kBeaconLen) return BEACON;
  if ((b[3] == HUB_STATUS || b[3] == HUB_STATUS2) && len >= kHeader + 1 && b[6] <= kMaxHubs &&
      len == kHeader + 1 + b[6] * (b[3] == HUB_STATUS2 ? kState2Len : kStateLen))
    return b[3];
  return 0;
}

bool decode(const uint8_t* b, size_t len, Speed* out) {
  if (type_of(b, len) != SPEED) return false;
  Speed s;
  s.seq = seq_of(b);
  s.hub = b[6];
  s.mode = Mode(b[7]);
  s.target = int8_t(b[8]);
  s.cap = b[9];
  if (s.hub < 1 || s.hub > kMaxHubs || b[7] > POWER || !speed_ok(s.target) || s.cap > 100)
    return false;
  *out = s;
  return true;
}

bool decode(const uint8_t* b, size_t len, HubStatus* out) {
  const uint8_t t = type_of(b, len);
  if (t != HUB_STATUS && t != HUB_STATUS2) return false;
  const size_t step = t == HUB_STATUS2 ? kState2Len : kStateLen;
  HubStatus s;
  s.seq = seq_of(b);
  s.n = b[6];
  size_t p = kHeader + 1;
  for (int i = 0; i < s.n; i++, p += step) {
    HubState& h = s.hubs[i];
    h.hub = b[p];
    const uint8_t f = b[p + 1];
    h.connected = f & 1;
    h.knob_took_over = f & 2;
    if ((f >> 2) > POWER) return false;
    h.mode = Mode(f >> 2);
    h.knob = int8_t(b[p + 2]);
    h.effective = int8_t(b[p + 3]);
    h.power = int8_t(b[p + 4]);
    h.battery_mv = uint16_t(b[p + 5] | (b[p + 6] << 8));
    if (t == HUB_STATUS2) {
      h.min_power = b[p + 8];
      h.max_power = b[p + 9];
      h.full_mv = uint16_t(b[p + 10] | (b[p + 11] << 8));
      if (h.min_power > 100 || h.max_power > 100) return false;
    }
    if (h.hub < 1 || h.hub > kMaxHubs || !speed_ok(h.knob) || !speed_ok(h.effective) ||
        !speed_ok(h.power))
      return false;
  }
  *out = s;
  return true;
}

int power_for(int r, int lo, int hi) {
  hi = hi > lo ? hi : lo;
  int mag = r < 0 ? -r : r;
  if (mag > 100) mag = 100;
  const int p = mag == 0 ? 0 : lo + ((mag - 1) * (hi - lo) + 49) / 99;
  return r < 0 ? -p : p;
}

int scaled_power(int pct, uint16_t full_mv, uint16_t battery_mv) {
  if (full_mv == 0 || battery_mv == 0) return pct;
  const long v = (long(pct) * full_mv * 2 + battery_mv) / (2L * battery_mv);  // rounded
  return v > 100 ? 100 : int(v);
}

int power_for_request(int r, const HubState& h) {
  const int lo = scaled_power(h.min_power, h.full_mv, h.battery_mv);
  const int hi = scaled_power(h.max_power, h.full_mv, h.battery_mv);
  return power_for(r, lo, hi);
}

float motor_level(int power, uint16_t battery_mv) {
  const float mv = battery_mv ? float(battery_mv) : kNominalMv;
  return float(power < 0 ? -power : power) * mv / kNominalMv;
}

bool decode(const uint8_t* b, size_t len, Limits* out) {
  if (type_of(b, len) != LIMITS) return false;
  Limits s;
  s.seq = seq_of(b);
  s.hub = b[6];
  s.min_power = b[7];
  s.max_power = b[8];
  if (s.hub < 1 || s.hub > kMaxHubs || s.min_power > s.max_power || s.max_power > 100) return false;
  *out = s;
  return true;
}

size_t encode(const Imu& s, uint8_t* b) {
  if (s.node < 1 || s.node > kMaxNodes || s.n_prev > kImuBatch || s.n_cur > kImuBatch ||
      !scale_ok(s.gyro_dps_lsb) || !scale_ok(s.accel_g_lsb))
    return 0;
  header(b, IMU, s.seq);
  b[6] = s.node;
  b[7] = s.boot;
  b[8] = 0;  // reserved
  b[9] = s.n_prev;
  b[10] = s.n_cur;
  put_f32(b + 11, s.gyro_dps_lsb);
  put_f32(b + 15, s.accel_g_lsb);
  size_t p = kImuHead;
  auto put = [&](const ImuSample* v, int n) {
    for (int i = 0; i < n; i++, p += kImuSampleLen) {
      for (int k = 0; k < 3; k++) {
        put_i16(b + p + 2 * k, v[i].g[k]);
        put_i16(b + p + 6 + 2 * k, v[i].a[k]);
      }
      b[p + 12] = uint8_t(v[i].dt_us);
      b[p + 13] = uint8_t(v[i].dt_us >> 8);
    }
  };
  put(s.prev, s.n_prev);
  put(s.cur, s.n_cur);
  return p;
}

bool decode(const uint8_t* b, size_t len, Imu* out) {
  if (type_of(b, len) != IMU) return false;
  Imu s;
  s.seq = seq_of(b);
  s.node = b[6];
  s.boot = b[7];
  s.n_prev = b[9];
  s.n_cur = b[10];
  s.gyro_dps_lsb = get_f32(b + 11);
  s.accel_g_lsb = get_f32(b + 15);
  if (s.node < 1 || s.node > kMaxNodes || !scale_ok(s.gyro_dps_lsb) || !scale_ok(s.accel_g_lsb))
    return false;
  size_t p = kImuHead;
  auto get = [&](ImuSample* v, int n) {
    for (int i = 0; i < n; i++, p += kImuSampleLen) {
      for (int k = 0; k < 3; k++) {
        v[i].g[k] = get_i16(b + p + 2 * k);
        v[i].a[k] = get_i16(b + p + 6 + 2 * k);
      }
      v[i].dt_us = uint16_t(b[p + 12] | (b[p + 13] << 8));
    }
  };
  get(s.prev, s.n_prev);
  get(s.cur, s.n_cur);
  *out = s;
  return true;
}

size_t encode(const NodeStatus& s, uint8_t* b) {
  if (s.node < 1 || s.node > kMaxNodes) return 0;
  header(b, NODE_STATUS, s.seq);
  b[6] = s.node;
  b[7] = s.boot;
  b[8] = uint8_t(s.battery_mv);
  b[9] = uint8_t(s.battery_mv >> 8);
  b[10] = uint8_t(s.rate_hz);
  b[11] = uint8_t(s.rate_hz >> 8);
  b[12] = uint8_t(s.dropped);
  b[13] = uint8_t(s.dropped >> 8);
  b[14] = uint8_t(s.overflow);
  b[15] = uint8_t(s.overflow >> 8);
  b[16] = uint8_t((s.charging ? 1 : 0) | (s.cal_valid ? 2 : 0) | (s.still ? 4 : 0));
  for (int k = 0; k < 3; k++) {
    put_i16(b + 17 + 2 * k, s.bias_mdps[k]);
    put_i16(b + 23 + 2 * k, s.up_e4[k]);
  }
  return kStatusLen;
}

bool decode(const uint8_t* b, size_t len, NodeStatus* out) {
  if (type_of(b, len) != NODE_STATUS) return false;
  NodeStatus s;
  s.seq = seq_of(b);
  s.node = b[6];
  s.boot = b[7];
  s.battery_mv = uint16_t(b[8] | (b[9] << 8));
  s.rate_hz = uint16_t(b[10] | (b[11] << 8));
  s.dropped = uint16_t(b[12] | (b[13] << 8));
  s.overflow = uint16_t(b[14] | (b[15] << 8));
  s.charging = b[16] & 1;
  s.cal_valid = b[16] & 2;
  s.still = b[16] & 4;
  for (int k = 0; k < 3; k++) {
    s.bias_mdps[k] = get_i16(b + 17 + 2 * k);
    s.up_e4[k] = get_i16(b + 23 + 2 * k);
  }
  if (s.node < 1 || s.node > kMaxNodes) return false;
  *out = s;
  return true;
}

size_t encode(const Beacon& s, uint8_t* b) {
  header(b, BEACON, s.seq);
  b[6] = s.channel;
  return kBeaconLen;
}

bool decode(const uint8_t* b, size_t len, Beacon* out) {
  if (type_of(b, len) != BEACON) return false;
  out->seq = seq_of(b);
  out->channel = b[6];
  return true;
}

size_t ImuReassembler::emit(const ImuSample* s, int n, const Imu& p, ImuOut* out) {
  for (int i = 0; i < n; i++) {
    t_us_ += s[i].dt_us;
    avg_dt_us_ += 0.02f * (float(s[i].dt_us) - avg_dt_us_);
    out[i].t_us = t_us_;
    for (int k = 0; k < 3; k++) {
      out[i].g[k] = float(s[i].g[k]) * p.gyro_dps_lsb;
      out[i].a[k] = float(s[i].a[k]) * p.accel_g_lsb;
    }
  }
  return size_t(n);
}

size_t ImuReassembler::push(const Imu& p, ImuOut* out) {
  ++packets_;
  const int diff = have_ ? int(int16_t(uint16_t(p.seq - last_))) : 0;
  // a node restart, or a stream so far off that it cannot be this one: start over
  if (!have_ || p.boot != boot_ || diff < -100 || diff > 1000) {
    if (have_) ++resyncs_;
    t_us_ = 0;
    have_ = true;
    boot_ = p.boot;
    last_ = p.seq;
    size_t n = emit(p.prev, p.n_prev, p, out);
    return n + emit(p.cur, p.n_cur, p, out + n);
  }
  if (diff <= 0) {
    ++dups_;
    return 0;
  }
  size_t n = 0;
  if (diff >= 2) {
    const int lost = diff - 2;  // batches before prev that no packet carries
    if (lost > 0) {
      lost_ += uint32_t(lost);
      t_us_ += int64_t(float(lost) * kImuBatch * avg_dt_us_);
    }
    ++recovered_;
    n = emit(p.prev, p.n_prev, p, out);
  }
  last_ = p.seq;
  return n + emit(p.cur, p.n_cur, p, out + n);
}

}  // namespace trainlink
