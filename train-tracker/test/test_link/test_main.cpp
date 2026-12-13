#include <unity.h>

#include <cstring>

#include "trainlink.h"

using namespace trainlink;

void setUp() {}
void tearDown() {}

void test_speed_round_trip() {
  Speed s;
  s.seq = 0xBEEF;
  s.hub = 3;
  s.mode = AUTO;
  s.target = -42;
  s.cap = 60;
  uint8_t b[kMaxPacket];
  const size_t n = encode(s, b);
  TEST_ASSERT_EQUAL(10, n);
  TEST_ASSERT_EQUAL(SPEED, type_of(b, n));
  Speed d;
  TEST_ASSERT_TRUE(decode(b, n, &d));
  TEST_ASSERT_EQUAL(0xBEEF, d.seq);
  TEST_ASSERT_EQUAL(3, d.hub);
  TEST_ASSERT_EQUAL(AUTO, d.mode);
  TEST_ASSERT_EQUAL(-42, d.target);
  TEST_ASSERT_EQUAL(60, d.cap);
  HubStatus wrong;
  TEST_ASSERT_FALSE(decode(b, n, &wrong));
}

void test_status_round_trip() {
  HubStatus s;
  s.seq = 7;
  s.n = 2;
  s.hubs[0] = {1, true, POWER, false, 0, 55, 63, 8950, 12, 71, 9000};
  s.hubs[1] = {4, false, MANUAL, true, -100, -100, -70, 0};
  uint8_t b[kMaxPacket];
  const size_t n = encode(s, b);
  TEST_ASSERT_EQUAL(7 + 2 * 12, n);
  TEST_ASSERT_EQUAL(HUB_STATUS2, type_of(b, n));
  HubStatus d;
  TEST_ASSERT_TRUE(decode(b, n, &d));
  TEST_ASSERT_EQUAL(7, d.seq);
  TEST_ASSERT_EQUAL(2, d.n);
  TEST_ASSERT_EQUAL(1, d.hubs[0].hub);
  TEST_ASSERT_TRUE(d.hubs[0].connected);
  TEST_ASSERT_EQUAL(POWER, d.hubs[0].mode);
  TEST_ASSERT_FALSE(d.hubs[0].knob_took_over);
  TEST_ASSERT_EQUAL(55, d.hubs[0].effective);
  TEST_ASSERT_EQUAL(63, d.hubs[0].power);
  TEST_ASSERT_EQUAL(8950, d.hubs[0].battery_mv);
  TEST_ASSERT_EQUAL(12, d.hubs[0].min_power);
  TEST_ASSERT_EQUAL(71, d.hubs[0].max_power);
  TEST_ASSERT_EQUAL(9000, d.hubs[0].full_mv);
  TEST_ASSERT_EQUAL(4, d.hubs[1].hub);
  TEST_ASSERT_FALSE(d.hubs[1].connected);
  TEST_ASSERT_TRUE(d.hubs[1].knob_took_over);
  TEST_ASSERT_EQUAL(-100, d.hubs[1].knob);
  TEST_ASSERT_EQUAL(-70, d.hubs[1].power);
}

void test_bad_input_rejected() {
  uint8_t b[kMaxPacket];
  Speed s;
  s.hub = 0;
  TEST_ASSERT_EQUAL(0, encode(s, b));
  s.hub = 6;
  TEST_ASSERT_EQUAL(0, encode(s, b));
  s.hub = 1;
  s.target = 101;
  TEST_ASSERT_EQUAL(0, encode(s, b));
  s.target = 0;
  s.cap = 101;
  TEST_ASSERT_EQUAL(0, encode(s, b));
  s.cap = 100;
  const size_t n = encode(s, b);
  TEST_ASSERT_EQUAL(10, n);

  Speed d;
  TEST_ASSERT_FALSE(decode(b, n - 1, &d));  // short
  uint8_t c[kMaxPacket];
  memcpy(c, b, n);
  c[0] = 'X';  // magic
  TEST_ASSERT_FALSE(decode(c, n, &d));
  memcpy(c, b, n);
  c[2] = kVersion + 1;
  TEST_ASSERT_FALSE(decode(c, n, &d));
  memcpy(c, b, n);
  c[6] = 9;  // hub out of range
  TEST_ASSERT_FALSE(decode(c, n, &d));
  memcpy(c, b, n);
  c[7] = 5;  // mode
  TEST_ASSERT_FALSE(decode(c, n, &d));
  memcpy(c, b, n);
  c[8] = uint8_t(-120);  // target
  TEST_ASSERT_FALSE(decode(c, n, &d));

  HubStatus h;
  h.n = 6;
  TEST_ASSERT_EQUAL(0, encode(h, b));
  h.n = 1;
  h.hubs[0].hub = 2;
  const size_t m = encode(h, b);
  TEST_ASSERT_EQUAL(19, m);
  HubStatus hd;
  TEST_ASSERT_FALSE(decode(b, m + 1, &hd));  // length must match n
  b[6] = 2;                                  // n says 2, only 1 present
  TEST_ASSERT_FALSE(decode(b, m, &hd));
  TEST_ASSERT_EQUAL(0, type_of(b, 3));
}

// A controller with the first layout (8 bytes per hub, no power map).
void test_old_status_decodes() {
  const uint8_t b[] = {'E', 'L', kVersion, HUB_STATUS, 3, 0, 1,
                       2, 1, 0, 40, 33, 0x2e, 0x22, 0};
  HubStatus d;
  TEST_ASSERT_TRUE(decode(b, sizeof b, &d));
  TEST_ASSERT_EQUAL(1, d.n);
  TEST_ASSERT_EQUAL(2, d.hubs[0].hub);
  TEST_ASSERT_EQUAL(33, d.hubs[0].power);
  TEST_ASSERT_EQUAL(0x222e, d.hubs[0].battery_mv);
  TEST_ASSERT_FALSE(has_limits(d.hubs[0]));
}

void test_power_for() {
  TEST_ASSERT_EQUAL(0, power_for(0, 10, 70));
  TEST_ASSERT_EQUAL(10, power_for(1, 10, 70));
  TEST_ASSERT_EQUAL(70, power_for(100, 10, 70));
  TEST_ASSERT_EQUAL(-70, power_for(-120, 10, 70));
  TEST_ASSERT_EQUAL(40, power_for(50, 10, 70));  // 10 + (49*60+49)/99
  TEST_ASSERT_EQUAL(30, power_for(77, 30, 20));  // hi below lo: flat
}

void test_power_for_request() {
  HubState h;
  h.min_power = 10;
  h.max_power = 70;
  TEST_ASSERT_EQUAL(40, power_for_request(50, h));  // no voltages: no scaling
  h.full_mv = 9000;
  h.battery_mv = 7500;  // drained: 12 .. 84
  TEST_ASSERT_EQUAL(12, power_for_request(1, h));
  TEST_ASSERT_EQUAL(84, power_for_request(100, h));
  TEST_ASSERT_EQUAL(-84, power_for_request(-100, h));
  h.battery_mv = 5500;  // the scaling runs out
  TEST_ASSERT_EQUAL(100, power_for_request(100, h));
  TEST_ASSERT_EQUAL(0, power_for_request(0, h));
}

void test_motor_level() {
  TEST_ASSERT_EQUAL_FLOAT(40, motor_level(40, 0));    // battery unknown: nominal
  TEST_ASSERT_EQUAL_FLOAT(32, motor_level(-40, 7200));  // 40 % of 7.2 V = 32 % of 9 V
  TEST_ASSERT_EQUAL_FLOAT(0, motor_level(0, 7200));
}

void test_limits_and_power_mode() {
  uint8_t b[kMaxPacket];
  Limits l;
  l.seq = 3;
  l.hub = 2;
  l.min_power = 15;
  l.max_power = 80;
  const size_t n = encode(l, b);
  TEST_ASSERT_EQUAL(9, n);
  TEST_ASSERT_EQUAL(LIMITS, type_of(b, n));
  Limits d;
  TEST_ASSERT_TRUE(decode(b, n, &d));
  TEST_ASSERT_EQUAL(2, d.hub);
  TEST_ASSERT_EQUAL(15, d.min_power);
  TEST_ASSERT_EQUAL(80, d.max_power);
  Speed wrong;
  TEST_ASSERT_FALSE(decode(b, n, &wrong));
  l.min_power = 90;  // above max
  TEST_ASSERT_EQUAL(0, encode(l, b));
  Speed s;
  s.mode = POWER;
  s.target = -55;
  TEST_ASSERT_EQUAL(10, encode(s, b));
  Speed e;
  TEST_ASSERT_TRUE(decode(b, 10, &e));
  TEST_ASSERT_EQUAL(POWER, e.mode);
  TEST_ASSERT_EQUAL(-55, e.target);
}

static Imu make_imu(uint16_t seq, int n_prev = kImuBatch, int n_cur = kImuBatch) {
  Imu m;
  m.seq = seq;
  m.node = 2;
  m.boot = 9;
  m.gyro_dps_lsb = 0.061f;
  m.accel_g_lsb = 1.0f / 16384;
  m.n_prev = uint8_t(n_prev);
  m.n_cur = uint8_t(n_cur);
  // sample value = global sample index (batch b holds b*8 .. b*8+7), 5 ms apart
  for (int i = 0; i < n_prev; i++) {
    m.prev[i].g[2] = int16_t((seq - 1) * kImuBatch + i);
    m.prev[i].a[0] = int16_t(-i);
    m.prev[i].dt_us = 5000;
  }
  for (int i = 0; i < n_cur; i++) {
    m.cur[i].g[2] = int16_t(seq * kImuBatch + i);
    m.cur[i].a[0] = int16_t(-i);
    m.cur[i].dt_us = 5000;
  }
  return m;
}

void test_imu_round_trip() {
  Imu m = make_imu(0xFFFE);
  m.cur[3].g[0] = -32768;
  m.cur[3].a[2] = 32767;
  m.cur[7].dt_us = 65535;
  uint8_t b[kMaxPacket];
  const size_t n = encode(m, b);
  TEST_ASSERT_EQUAL(19 + 14 * 16, n);
  TEST_ASSERT_TRUE(n <= kMaxPacket);
  TEST_ASSERT_EQUAL(IMU, type_of(b, n));
  Imu d;
  TEST_ASSERT_TRUE(decode(b, n, &d));
  TEST_ASSERT_EQUAL(0xFFFE, d.seq);
  TEST_ASSERT_EQUAL(2, d.node);
  TEST_ASSERT_EQUAL(9, d.boot);
  TEST_ASSERT_EQUAL_FLOAT(0.061f, d.gyro_dps_lsb);
  TEST_ASSERT_EQUAL(8, d.n_prev);
  TEST_ASSERT_EQUAL(-32768, d.cur[3].g[0]);
  TEST_ASSERT_EQUAL(32767, d.cur[3].a[2]);
  TEST_ASSERT_EQUAL(65535, d.cur[7].dt_us);
  TEST_ASSERT_EQUAL(int16_t(0xFFFD * 8 + 5), d.prev[5].g[2]);
  TEST_ASSERT_EQUAL(-6, d.cur[6].a[0]);
  // short batches
  Imu s = make_imu(5, 0, 3);
  const size_t ns = encode(s, b);
  TEST_ASSERT_EQUAL(19 + 14 * 3, ns);
  TEST_ASSERT_TRUE(decode(b, ns, &d));
  TEST_ASSERT_EQUAL(0, d.n_prev);
  TEST_ASSERT_EQUAL(3, d.n_cur);
}

void test_imu_bad_input_rejected() {
  uint8_t b[kMaxPacket];
  Imu m = make_imu(1);
  const size_t n = encode(m, b);
  Imu d;
  TEST_ASSERT_FALSE(decode(b, n - 1, &d));  // truncated
  TEST_ASSERT_FALSE(decode(b, n + 1, &d));
  uint8_t c[kMaxPacket];
  memcpy(c, b, n);
  c[9] = 9;  // n_prev too big
  TEST_ASSERT_FALSE(decode(c, n, &d));
  memcpy(c, b, n);
  c[6] = 0;  // node 0
  TEST_ASSERT_FALSE(decode(c, n, &d));
  memcpy(c, b, n);
  c[6] = kMaxNodes + 1;
  TEST_ASSERT_FALSE(decode(c, n, &d));
  memcpy(c, b, n);
  c[13] = 0x7F; c[14] = 0xFF;  // gyro scale NaN
  c[12] = 0xFF; c[11] = 0xFF;
  TEST_ASSERT_FALSE(decode(c, n, &d));
  m.gyro_dps_lsb = 0;
  TEST_ASSERT_EQUAL(0, encode(m, b));
  m = make_imu(1);
  m.n_cur = 9;
  TEST_ASSERT_EQUAL(0, encode(m, b));
  m = make_imu(1);
  m.node = 0;
  TEST_ASSERT_EQUAL(0, encode(m, b));
  // the controller's packet types reject it, and it rejects theirs
  Speed sp, spd;
  const size_t nsp = encode(sp, c);
  TEST_ASSERT_FALSE(decode(c, nsp, &d));
  encode(m = make_imu(1), b);
  TEST_ASSERT_FALSE(decode(b, n, &spd));
  HubStatus hs;
  Limits li;
  TEST_ASSERT_FALSE(decode(b, n, &hs));
  TEST_ASSERT_FALSE(decode(b, n, &li));
  // a controller only sees "not mine": type_of() is the new type, decode() of the old ones fails
  TEST_ASSERT_EQUAL(IMU, type_of(b, n));
}

void test_node_status_and_beacon() {
  NodeStatus s;
  s.seq = 77;
  s.node = 3;
  s.boot = 200;
  s.battery_mv = 3987;
  s.rate_hz = 199;
  s.dropped = 4;
  s.overflow = 65000;
  s.charging = true;
  s.cal_valid = true;
  s.bias_mdps[0] = -812;
  s.bias_mdps[2] = 32000;
  s.up_e4[0] = -10000;
  s.up_e4[1] = 12;
  uint8_t b[kMaxPacket];
  const size_t n = encode(s, b);
  TEST_ASSERT_EQUAL(NODE_STATUS, type_of(b, n));
  NodeStatus d;
  TEST_ASSERT_TRUE(decode(b, n, &d));
  TEST_ASSERT_EQUAL(77, d.seq);
  TEST_ASSERT_EQUAL(3, d.node);
  TEST_ASSERT_EQUAL(3987, d.battery_mv);
  TEST_ASSERT_EQUAL(199, d.rate_hz);
  TEST_ASSERT_EQUAL(4, d.dropped);
  TEST_ASSERT_EQUAL(65000, d.overflow);
  TEST_ASSERT_TRUE(d.charging);
  TEST_ASSERT_TRUE(d.cal_valid);
  TEST_ASSERT_FALSE(d.still);
  TEST_ASSERT_EQUAL(-812, d.bias_mdps[0]);
  TEST_ASSERT_EQUAL(32000, d.bias_mdps[2]);
  TEST_ASSERT_EQUAL(-10000, d.up_e4[0]);
  TEST_ASSERT_FALSE(decode(b, n - 1, &d));
  s.node = 9;
  TEST_ASSERT_EQUAL(0, encode(s, b));
  Beacon bc;
  bc.seq = 5;
  bc.channel = 6;
  const size_t nb = encode(bc, b);
  TEST_ASSERT_EQUAL(BEACON, type_of(b, nb));
  Beacon bd;
  TEST_ASSERT_TRUE(decode(b, nb, &bd));
  TEST_ASSERT_EQUAL(6, bd.channel);
  Speed sp;
  TEST_ASSERT_FALSE(decode(b, nb, &sp));
}

void test_reassembler_in_order_and_scaling() {
  ImuReassembler r;
  ImuOut o[ImuReassembler::kMaxOut];
  // the first packet carries prev + cur: seq 1 -> batches 0 and 1
  size_t n = r.push(make_imu(1), o);
  TEST_ASSERT_EQUAL(16, n);
  TEST_ASSERT_EQUAL(0, int(o[0].g[2] / 0.061f + 0.5f));
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 15 * 0.061f, o[15].g[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -3.0f / 16384, o[3].a[0]);
  TEST_ASSERT_EQUAL(5000 * 16, o[15].t_us);
  for (uint16_t s = 2; s < 50; s++) {
    n = r.push(make_imu(s), o);
    TEST_ASSERT_EQUAL(8, n);
    TEST_ASSERT_EQUAL(int64_t(s + 1) * 8 * 5000, o[7].t_us);
  }
  TEST_ASSERT_EQUAL(0, r.lost());
  TEST_ASSERT_EQUAL(0, r.duplicates());
  TEST_ASSERT_EQUAL(0, r.recovered());
}

void test_reassembler_dedupe_and_recovery() {
  ImuReassembler r;
  ImuOut o[ImuReassembler::kMaxOut];
  r.push(make_imu(10), o);
  TEST_ASSERT_EQUAL(8, r.push(make_imu(11), o));
  TEST_ASSERT_EQUAL(0, r.push(make_imu(11), o));  // duplicate
  TEST_ASSERT_EQUAL(0, r.push(make_imu(9), o));   // old
  TEST_ASSERT_EQUAL(2, r.duplicates());
  // packet 12 lost: 13's prev is batch 12, nothing is missing
  size_t n = r.push(make_imu(13), o);
  TEST_ASSERT_EQUAL(16, n);
  TEST_ASSERT_EQUAL(1, r.recovered());
  TEST_ASSERT_EQUAL(0, r.lost());
  // in-order check across the recovery: samples run 12*8 .. 13*8+7
  for (size_t i = 0; i < n; i++) TEST_ASSERT_EQUAL(int(12 * 8 + i), int(o[i].g[2] / 0.061f + 0.5f));
  TEST_ASSERT_EQUAL(int64_t(13 - 8) * 8 * 5000, o[15].t_us);  // the first packet held batches 9, 10
  // packets 14..16 lost: 17 carries batches 16 and 17, so 14 and 15 are gone for good
  n = r.push(make_imu(17), o);
  TEST_ASSERT_EQUAL(16, n);
  TEST_ASSERT_EQUAL(2, int(r.lost()));
  // the time of the lost batches is kept (2 x 8 x 5 ms)
  TEST_ASSERT_EQUAL(int64_t(17 - 8) * 8 * 5000, o[15].t_us);
  TEST_ASSERT_EQUAL(2, r.recovered());
}

void test_reassembler_wrap_and_restart() {
  ImuReassembler r;
  ImuOut o[ImuReassembler::kMaxOut];
  r.push(make_imu(65534), o);
  TEST_ASSERT_EQUAL(8, r.push(make_imu(65535), o));
  TEST_ASSERT_EQUAL(8, r.push(make_imu(0), o));  // wraps
  TEST_ASSERT_EQUAL(8, r.push(make_imu(1), o));
  TEST_ASSERT_EQUAL(0, r.lost());
  TEST_ASSERT_EQUAL(0, r.duplicates());
  // the node reboots: new boot id, seq starts again; no duplicate, samples flow
  Imu m = make_imu(0, 0, 8);
  m.boot = 10;
  TEST_ASSERT_EQUAL(8, r.push(m, o));
  TEST_ASSERT_EQUAL(1, r.resyncs());
  TEST_ASSERT_EQUAL(5000, o[0].t_us);
  m = make_imu(1);
  m.boot = 10;
  TEST_ASSERT_EQUAL(8, r.push(m, o));
  // same boot id but a seq far in the past is a restart too, not a long run of duplicates
  m = make_imu(5000);
  m.boot = 10;
  r.push(m, o);
  m = make_imu(3);
  m.boot = 10;
  TEST_ASSERT_EQUAL(16, r.push(m, o));
  TEST_ASSERT_EQUAL(3, r.resyncs());
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_speed_round_trip);
  RUN_TEST(test_status_round_trip);
  RUN_TEST(test_bad_input_rejected);
  RUN_TEST(test_old_status_decodes);
  RUN_TEST(test_power_for);
  RUN_TEST(test_power_for_request);
  RUN_TEST(test_motor_level);
  RUN_TEST(test_limits_and_power_mode);
  RUN_TEST(test_imu_round_trip);
  RUN_TEST(test_imu_bad_input_rejected);
  RUN_TEST(test_node_status_and_beacon);
  RUN_TEST(test_reassembler_in_order_and_scaling);
  RUN_TEST(test_reassembler_dedupe_and_recovery);
  RUN_TEST(test_reassembler_wrap_and_restart);
  return UNITY_END();
}
