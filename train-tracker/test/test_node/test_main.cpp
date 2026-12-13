#include <unity.h>

#include <cmath>
#include <cstdlib>

#include "node_core.h"

using namespace node;
using namespace trainlink;

void setUp() {}
void tearDown() {}

static ImuSample sample(int v) {
  ImuSample s;
  s.g[2] = int16_t(v);
  s.dt_us = 5000;
  return s;
}

void test_batcher_repeats_previous_batch() {
  ImuBatcher b;
  b.begin(2, 77, 0.061f, 0.00025f);
  Imu p;
  int packets = 0;
  for (int i = 0; i < 8 * 3; i++) {
    if (!b.add(sample(i), &p)) continue;
    ++packets;
    TEST_ASSERT_EQUAL(packets - 1, p.seq);
    TEST_ASSERT_EQUAL(2, p.node);
    TEST_ASSERT_EQUAL(77, p.boot);
    TEST_ASSERT_EQUAL(8, p.n_cur);
    TEST_ASSERT_EQUAL(packets == 1 ? 0 : 8, p.n_prev);
    TEST_ASSERT_EQUAL(i - 7, p.cur[0].g[2]);
    TEST_ASSERT_EQUAL(i, p.cur[7].g[2]);
    if (packets > 1) {
      TEST_ASSERT_EQUAL(i - 15, p.prev[0].g[2]);
      TEST_ASSERT_EQUAL(i - 8, p.prev[7].g[2]);
    }
    uint8_t buf[kMaxPacket];
    const size_t n = encode(p, buf);
    TEST_ASSERT_TRUE(n > 0 && n <= kMaxPacket);
  }
  TEST_ASSERT_EQUAL(3, packets);
  TEST_ASSERT_EQUAL(3, b.batches());
}

// batcher -> wire -> reassembler with a lossy link: every sample arrives once, in order
void test_batcher_through_lossy_link() {
  ImuBatcher b;
  b.begin(1, 5, 0.061f, 0.00025f);
  ImuReassembler r;
  ImuOut out[ImuReassembler::kMaxOut];
  Imu p;
  int next = 0, got = 0;
  srand(3);
  int lost_run = 0;
  for (int i = 0; i < 8 * 200; i++) {
    if (!b.add(sample(i), &p)) continue;
    uint8_t buf[kMaxPacket];
    const size_t n = encode(p, buf);
    // lose 30 % of packets, but never two in a row
    const bool lose = lost_run == 0 && (rand() % 100) < 30;
    lost_run = lose ? 1 : 0;
    if (lose) continue;
    Imu d;
    TEST_ASSERT_TRUE(decode(buf, n, &d));
    const size_t k = r.push(d, out);
    for (size_t j = 0; j < k; j++, got++) {
      const int v = int(std::lround(out[j].g[2] / 0.061f));
      if (got == 0) next = v;  // the first packet may start anywhere
      TEST_ASSERT_EQUAL(next++, v);
    }
  }
  TEST_ASSERT_EQUAL(0, r.lost());
  TEST_ASSERT_TRUE(got > 8 * 190);
}

void test_still_cal_accepts_still_window() {
  StillCal c(100);
  const float g[3] = {0.8f, -0.3f, 0.1f};
  const float a[3] = {0.0f, 0.1f, 0.995f};
  for (int i = 0; i < 99; i++) c.add(g, a);
  TEST_ASSERT_FALSE(c.done());
  c.add(g, a);
  TEST_ASSERT_TRUE(c.done());
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.8f, c.bias()[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.3f, c.bias()[1]);
  const float len = std::sqrt(c.up()[0] * c.up()[0] + c.up()[1] * c.up()[1] + c.up()[2] * c.up()[2]);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, len);
  TEST_ASSERT_TRUE(c.up()[2] > 0.99f);
}

void test_still_cal_rejects_motion_then_retries() {
  StillCal c(100);
  const float a[3] = {0, 0, 1.0f};
  // a window with vibration (accel steady 0.1 g off in alternation) is not still
  for (int i = 0; i < 100; i++) {
    const float g[3] = {0, 0, 0};
    const float av[3] = {0, 0, 1.0f + ((i & 1) ? 0.1f : -0.1f)};
    c.add(g, av);
  }
  TEST_ASSERT_FALSE(c.done());
  TEST_ASSERT_EQUAL(1, c.rejected());
  // slow hand rotation: gyro noisy
  for (int i = 0; i < 100; i++) {
    const float g[3] = {0, 0, (i & 1) ? 8.0f : -8.0f};
    c.add(g, a);
  }
  TEST_ASSERT_FALSE(c.done());
  TEST_ASSERT_EQUAL(2, c.rejected());
  // a constant spin (mean above 6 dps) is no bias either
  for (int i = 0; i < 100; i++) {
    const float g[3] = {0, 0, 20.0f};
    c.add(g, a);
  }
  TEST_ASSERT_FALSE(c.done());
  for (int i = 0; i < 100; i++) {
    const float g[3] = {0.2f, 0.2f, 0.2f};
    c.add(g, a);
  }
  TEST_ASSERT_TRUE(c.done());
  TEST_ASSERT_EQUAL(3, c.rejected());
}

void test_motion_watch() {
  MotionWatch w;
  const float bias[3] = {0.8f, 0, 0};
  w.set_bias(bias);
  const float still_g[3] = {0.9f, 0.1f, -0.2f}, a[3] = {0, 0, 1.0f};
  const float turn_g[3] = {0.8f, 0, 25.0f}, shake[3] = {0, 0, 1.2f};
  w.touch(0);
  for (uint32_t t = 0; t < 60000; t += 5) w.add(t, still_g, a);
  TEST_ASSERT_TRUE(w.still(60000, 59000));
  w.add(60000, turn_g, a);
  TEST_ASSERT_FALSE(w.still(60500, 1000));
  TEST_ASSERT_EQUAL(500, w.still_ms(60500));
  w.add(61000, still_g, shake);
  TEST_ASSERT_EQUAL(0, w.still_ms(61000));
  w.touch(70000);
  TEST_ASSERT_EQUAL(1000, w.still_ms(71000));
}

void test_to_counts() {
  TEST_ASSERT_EQUAL(0, to_counts(0, 0.061f));
  TEST_ASSERT_EQUAL(100, to_counts(100 * 0.061035f, 2000.0f / 32768));
  TEST_ASSERT_EQUAL(-100, to_counts(-100 * 0.061035f, 2000.0f / 32768));
  TEST_ASSERT_EQUAL(32767, to_counts(5000.0f, 0.061f));
  TEST_ASSERT_EQUAL(-32768, to_counts(-5000.0f, 0.061f));
  // M5Unified converts counts * (8 / 32768): the round trip is exact
  for (int c = -32768; c <= 32767; c += 97)
    TEST_ASSERT_EQUAL(c, to_counts(float(c) * (8.0f / 32768), 8.0f / 32768));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_batcher_repeats_previous_batch);
  RUN_TEST(test_batcher_through_lossy_link);
  RUN_TEST(test_still_cal_accepts_still_window);
  RUN_TEST(test_still_cal_rejects_motion_then_retries);
  RUN_TEST(test_motion_watch);
  RUN_TEST(test_to_counts);
  return UNITY_END();
}
