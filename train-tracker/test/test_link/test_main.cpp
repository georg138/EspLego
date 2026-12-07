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
  return UNITY_END();
}
