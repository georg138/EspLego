#include <unity.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "lap_stats.h"
#include "pipeline.h"
#include "segmenter.h"
#include "sim.h"
#include "spsc_ring.h"
#include "yaw_filter.h"

using namespace tracking;

void setUp() {}
void tearDown() {}

static int count_of(const std::string& hay, const std::string& needle) {
  int n = 0;
  for (size_t p = hay.find(needle); p != std::string::npos; p = hay.find(needle, p + 1)) ++n;
  return n;
}

// ---------------- yaw_filter ----------------

void test_bias_calibrated_while_parked() {
  Pipeline p;
  Sim s;
  s.run(p, 3.0f, 0, false);
  TEST_ASSERT_TRUE(p.yaw.calibrated());
  TEST_ASSERT_TRUE(p.yaw.stationary());
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.8f, p.yaw.bias_dps());
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, p.yaw.heading_deg());
  s.run(p, 30.0f, 0, false);  // a parked train must not drift
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, p.yaw.heading_deg());
}

void test_heading_after_calibration() {
  Pipeline p;
  Sim s;
  s.run(p, 2.5f, 0, false);
  s.run(p, 4.0f, 45.0f);  // 180 deg left
  s.run(p, 1.0f, 0);
  TEST_ASSERT_FLOAT_WITHIN(3.0f, 180.0f, p.yaw.heading_deg());
}

void test_yaw_axis_follows_gravity() {
  Pipeline p;
  Sim s;
  s.up_axis = 0;  // device standing on its side, gravity on -x
  s.up_sign = -1;
  s.run(p, 2.5f, 0, false);
  TEST_ASSERT_EQUAL_INT(0, p.yaw.axis());
  TEST_ASSERT_EQUAL_INT(-1, p.yaw.axis_sign());
  s.run(p, 2.0f, -45.0f);  // 90 deg right
  s.run(p, 0.5f, 0);
  TEST_ASSERT_FLOAT_WITHIN(3.0f, -90.0f, p.yaw.heading_deg());
}

void test_heading_with_jittery_timestamps() {
  Pipeline p;
  Sim s;
  s.jitter = 0.4f;
  s.run(p, 2.5f, 0, false);
  s.run(p, 2.0f, 45.0f);
  s.run(p, 0.5f, 0);
  TEST_ASSERT_FLOAT_WITHIN(3.0f, 90.0f, p.yaw.heading_deg());
}

void test_slow_rotation_is_not_stationary() {
  Pipeline p;
  Sim s;
  s.vib_g = 0;
  s.run(p, 3.0f, 8.0f, false);  // hand-turned slowly, no vibration
  TEST_ASSERT_FALSE(p.yaw.stationary());
}

// ---------------- segmenter ----------------

static void run_track(Pipeline& p, Sim& s, const std::vector<Phase>& ph) {
  s.run(p, 2.5f, 0, false);
  s.run(p, ph);
  s.run(p, 2.0f, 0);
}

void test_oval_segments() {
  Pipeline p;
  Sim s;
  run_track(p, s, {{2, 0}, curve(8, 45), {2, 0}, curve(8, 45), {2, 0}});
  int curves = 0;
  for (const auto& g : p.segments()) {
    if (g.type == SegType::CURVE_L) {
      ++curves;
      TEST_ASSERT_EQUAL_INT(8, g.pieces);
      TEST_ASSERT_FALSE(g.kink);
      TEST_ASSERT_FLOAT_WITHIN(8.0f, 180.0f, g.angle_deg);
    }
  }
  TEST_ASSERT_EQUAL_INT(2, curves);
  TEST_ASSERT_FLOAT_WITHIN(6.0f, 360.0f, p.yaw.heading_deg());
}

void test_right_curve_and_kink() {
  Pipeline p;
  Sim s;
  run_track(p, s, {{2, 0}, curve(1, -40), {2, 0}, curve(3, 40), {2, 0}});
  const Segment* k = nullptr;
  const Segment* l = nullptr;
  for (const auto& g : p.segments()) {
    if (g.type == SegType::CURVE_R) k = &g;
    if (g.type == SegType::CURVE_L) l = &g;
  }
  TEST_ASSERT_NOT_NULL(k);
  TEST_ASSERT_NOT_NULL(l);
  TEST_ASSERT_EQUAL_INT(1, k->pieces);
  TEST_ASSERT_TRUE(k->kink);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -22.5f, k->angle_rounded);
  TEST_ASSERT_EQUAL_INT(3, l->pieces);
  TEST_ASSERT_FALSE(l->kink);
}

void test_slow_kink_detected() {
  Pipeline p;
  Sim s;
  run_track(p, s, {{2, 0}, curve(1, 20), {2, 0}});
  int kinks = 0;
  for (const auto& g : p.segments()) kinks += g.kink;
  TEST_ASSERT_EQUAL_INT(1, kinks);
}

void test_bump_is_ignored() {
  Pipeline p;
  Sim s;
  run_track(p, s, {{2, 0}, {0.1f, 60}, {2, 0}});
  for (const auto& g : p.segments()) TEST_ASSERT_EQUAL(SegType::STRAIGHT, g.type);
}

void test_r40_vs_r56() {
  Pipeline p;
  Sim s;
  const float r40 = 45.0f, r56 = 45.0f / 1.4f;
  run_track(p, s, {{1, 0}, curve(4, r40), {1, 0}, curve(4, r56), {1, 0}, curve(4, r40),
                   {1, 0}, curve(4, r56), {1, 0}});
  int n40 = 0, n56 = 0;
  for (const auto& g : p.segments()) {
    if (g.type == SegType::STRAIGHT) continue;
    TEST_ASSERT_EQUAL_INT(4, g.pieces);
    if (!g.radius_certain) continue;  // the very first curve has no reference yet
    (g.radius == Radius::R40 ? n40 : n56)++;
    // rate decides: 45 -> R40, 32 -> R56
    TEST_ASSERT_EQUAL(g.mean_rate > 38.0f ? Radius::R40 : Radius::R56, g.radius);
  }
  TEST_ASSERT_TRUE(n40 >= 1);
  TEST_ASSERT_TRUE(n56 >= 1);
}

void test_single_radius_is_uncertain() {
  Pipeline p;
  Sim s;
  run_track(p, s, {{1, 0}, curve(4, 45), {1, 0}, curve(4, 45), {1, 0}});
  for (const auto& g : p.segments())
    if (g.type != SegType::STRAIGHT) {
      TEST_ASSERT_FALSE(g.radius_certain);
      TEST_ASSERT_EQUAL(Radius::R40, g.radius);
    }
}

// ---------------- radius_est ----------------

// One oval of one radius at a speed: the accel estimate must find the radius
// without any second cluster to compare with.
// accel = false: the sim leaves the centripetal accel out (turn rate unchanged).
static std::vector<Segment> radius_run(float radius_m, float speed, float tilt_g = 0,
                                       bool accel = true) {
  Pipeline p;
  Sim s;
  s.speed_mps = accel ? speed : 0.0f;
  s.tilt_g = tilt_g;
  const float rate = speed / radius_m * 180.0f / 3.14159265f;
  run_track(p, s, {{2, 0}, curve(8, rate), {2, 0}, curve(8, rate), {2, 0}});
  std::vector<Segment> out;
  for (const auto& g : p.segments())
    if (g.type != SegType::STRAIGHT) out.push_back(g);
  return out;
}

// 0.4 m/s with the sim's 0.03 g vibration: comfortably above the noise floor
// (slower trains are noisier; see the README).
void test_accel_radius_r40_only() {
  const auto v = radius_run(0.32f, 0.4f);
  TEST_ASSERT_EQUAL_INT(2, int(v.size()));
  for (const auto& g : v) {
    TEST_ASSERT_TRUE(g.radius_cm_valid);
    TEST_ASSERT_FLOAT_WITHIN(5.0f, 32.0f, g.radius_cm_mean);
    TEST_ASSERT_TRUE(g.radius_certain);
    TEST_ASSERT_EQUAL(Radius::R40, g.radius);
  }
  TEST_ASSERT_EQUAL_INT(2, v.back().radius_cm_n);  // pooled with the first curve
}

void test_accel_radius_r56_only() {
  const auto v = radius_run(0.448f, 0.4f);
  TEST_ASSERT_EQUAL_INT(2, int(v.size()));
  for (const auto& g : v) {
    TEST_ASSERT_TRUE(g.radius_cm_valid);
    TEST_ASSERT_FLOAT_WITHIN(6.0f, 44.8f, g.radius_cm_mean);
    TEST_ASSERT_EQUAL(Radius::R56, g.radius);
  }
}

void test_accel_radius_cancels_floor_tilt() {
  // 0.5 deg of tilt = 0.009 g, about half the R56 signal at 0.4 m/s
  const auto v = radius_run(0.448f, 0.4f, 0.009f);
  for (const auto& g : v) {
    TEST_ASSERT_TRUE(g.radius_cm_valid);
    TEST_ASSERT_FLOAT_WITHIN(6.0f, 44.8f, g.radius_cm_mean);
  }
}

void test_accel_radius_mixed_pools_separately() {
  // R40 and R56 alternating at one speed: each pools only with its own kind
  Pipeline p;
  Sim s;
  s.speed_mps = 0.4f;
  const float r40 = 0.4f / 0.32f * 57.29578f, r56 = 0.4f / 0.448f * 57.29578f;
  run_track(p, s, {{2, 0}, curve(4, r40), {2, 0}, curve(4, r56), {2, 0}, curve(4, r40),
                   {2, 0}, curve(4, r56), {2, 0}});
  int n = 0;
  for (const auto& g : p.segments()) {
    if (g.type == SegType::STRAIGHT) continue;
    ++n;
    TEST_ASSERT_TRUE(g.radius_cm_valid);
    TEST_ASSERT_EQUAL(g.mean_rate > 60.0f ? Radius::R40 : Radius::R56, g.radius);
  }
  TEST_ASSERT_EQUAL_INT(4, n);
}

void test_accel_radius_invalid_without_signal() {
  // no centripetal accel at all: falls back to the turn-rate clusters
  const auto v = radius_run(0.32f, 0.25f, 0, false);
  TEST_ASSERT_EQUAL_INT(2, int(v.size()));
  for (const auto& g : v) TEST_ASSERT_FALSE(g.radius_cm_valid);
}

// ---------------- lap_stats ----------------

// lap = straight, 7 pieces, straight, 1-piece kink, straight, 8 pieces = 360 deg
static std::vector<Phase> kink_lap() {
  return {{2, 0}, curve(7, 45), {2, 0}, curve(1, 45), {2, 0}, curve(8, 45)};
}

void test_manual_laps_with_kinks() {
  Pipeline p;
  p.laps.set_expected_kinks(1);
  Sim s;
  s.run(p, 2.5f, 0, false);
  p.lap_mark();  // start of lap 1
  for (int lap = 0; lap < 3; lap++) {
    s.run(p, kink_lap());
    s.run(p, 1.0f, 0);
    p.lap_mark();
  }
  s.run(p, 1.0f, 0);
  TEST_ASSERT_EQUAL_INT(3, p.laps.lap_count());
  for (const auto& l : p.laps.history()) {
    TEST_ASSERT_EQUAL_INT(1, l.kinks);
    TEST_ASSERT_TRUE(l.heading_error_deg < 6.0f);
    TEST_ASSERT_EQUAL_INT(1, count_of(l.sequence, "L7"));
    TEST_ASSERT_EQUAL_INT(1, count_of(l.sequence, "L1k"));
  }
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 100.0f, p.laps.kink_rate_pct());
  TEST_ASSERT_TRUE(p.laps.mean_heading_error_deg() < 6.0f);
}

void test_auto_lap_closes_on_360() {
  Pipeline p;
  p.laps.set_mode(LapStats::Mode::AUTO);
  Sim s;
  s.run(p, 2.5f, 0, false);
  for (int i = 0; i < 3; i++) s.run(p, {{2, 0}, curve(8, 45), {2, 0}, curve(8, 45)});
  s.run(p, 2.0f, 0);
  TEST_ASSERT_TRUE(p.laps.lap_count() >= 2);
  for (const auto& l : p.laps.history()) {
    TEST_ASSERT_FLOAT_WITHIN(15.0f, 360.0f, l.heading_deg);
    TEST_ASSERT_EQUAL_INT(2, count_of(l.sequence, "L8"));  // curve in progress stays in lap
  }
}

void test_lap_totals_do_not_count_extra_kinks() {
  LapStats ls;
  ls.set_expected_kinks(2);
  Segment k;
  k.type = SegType::CURVE_L;
  k.pieces = 1;
  k.kink = true;
  k.angle_deg = k.angle_rounded = 22.5f;
  ls.mark(0, 0);
  ls.on_segment(k);  // lap 1: 1 of 2
  ls.mark(358.0f, 1000000);
  ls.on_segment(k);
  ls.on_segment(k);
  ls.on_segment(k);  // lap 2: 3 detected, 2 expected
  ls.mark(724.0f, 2000000);
  TEST_ASSERT_EQUAL_INT(2, ls.lap_count());
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 75.0f, ls.kink_rate_pct());  // (1+2)/4
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 4.0f, ls.mean_heading_error_deg());  // (2 + 6) / 2
}

void test_ring() {
  static int store[4];
  SpscRing<int> r;
  r.init(store, 4);
  for (int i = 0; i < 6; i++) r.push(i);
  TEST_ASSERT_EQUAL_UINT(2, r.dropped());
  int v;
  for (int i = 0; i < 4; i++) {
    TEST_ASSERT_TRUE(r.pop(v));
    TEST_ASSERT_EQUAL_INT(i, v);
  }
  TEST_ASSERT_FALSE(r.pop(v));
}

// ---------------- recorded runs (test/data) ----------------
// Real CoreS3 recordings on the layout: 180 deg R56, straight, 90 deg R40,
// straight, 90 deg R40, straight (16-stud straights, left turns).
// run_004 ~0.8 m/s, run_006 ~0.5 m/s. Both start moving < 1 s after REC, so
// they have no stationary second to calibrate on and predate the "#cal" line:
// the parked end of the run (its last second) is fed in front instead.

static std::vector<Segment> replay_file(const char* name) {
  std::string path = __FILE__;
  path = path.substr(0, path.find_last_of('/')) + "/../data/" + name;
  FILE* f = fopen(path.c_str(), "r");
  TEST_ASSERT_NOT_NULL_MESSAGE(f, path.c_str());
  std::vector<Sample> all;
  float cal[6];
  bool have_cal = false;
  char line[256];
  while (fgets(line, sizeof line, f)) {
    if (strncmp(line, "#cal,", 5) == 0) {
      have_cal = sscanf(line + 5, "%f,%f,%f,%f,%f,%f", &cal[0], &cal[1], &cal[2], &cal[3],
                        &cal[4], &cal[5]) == 6;
      continue;
    }
    Sample s;
    long long t;
    if (sscanf(line, "%lld,%f,%f,%f,%f,%f,%f", &t, &s.gx, &s.gy, &s.gz, &s.ax, &s.ay, &s.az) != 7)
      continue;
    s.t_us = t + 1500000;
    all.push_back(s);
  }
  fclose(f);
  Pipeline p;
  if (have_cal) {
    p.yaw.set_calibration(cal, cal + 3);
  } else {
    Sample m{};
    int n = 0;
    for (const auto& s : all)
      if (s.t_us > all.back().t_us - 1000000) {
        m.gx += s.gx; m.gy += s.gy; m.gz += s.gz;
        m.ax += s.ax; m.ay += s.ay; m.az += s.az;
        ++n;
      }
    m.gx /= n; m.gy /= n; m.gz /= n; m.ax /= n; m.ay /= n; m.az /= n;
    for (int64_t t = 0; t < 1500000; t += 5000) {
      Sample s = m;
      s.t_us = t;
      p.feed(s);
    }
  }
  TEST_ASSERT_TRUE(p.yaw.calibrated());
  // collect as they come: segments() only keeps the most recent ones
  std::vector<Segment> out;
  uint32_t seen = p.segment_count();
  for (const auto& s : all) {
    p.feed(s);
    const auto& segs = p.segments();
    for (uint32_t k = p.segment_count() - seen; k > 0; k--) {
      const auto& g = segs[segs.size() - k];
      if (g.type != SegType::STRAIGHT) out.push_back(g);
    }
    seen = p.segment_count();
  }
  return out;
}

// first_big: index of the first 180 deg R56 curve in the run (0..2)
static void check_layout_run(const char* name, SegType dir, int first_big) {
  const auto v = replay_file(name);
  TEST_ASSERT_EQUAL_INT(9, int(v.size()));  // 3 laps
  bool seen56 = false;
  for (size_t i = 0; i < v.size(); i++) {
    const auto& g = v[i];
    const bool big = (i + 3 - first_big) % 3 == 0;
    char msg[96];
    snprintf(msg, sizeof msg, "%s curve %u: %d pc, %.1f cm", name, unsigned(i), g.pieces,
             g.radius_cm);
    TEST_ASSERT_EQUAL_INT_MESSAGE(big ? 8 : 4, g.pieces, msg);
    TEST_ASSERT_EQUAL_MESSAGE(dir, g.type, msg);
    TEST_ASSERT_TRUE_MESSAGE(g.radius_cm_valid, msg);
    // before the first R56 curve there is nothing to compare with
    if (seen56) TEST_ASSERT_EQUAL_MESSAGE(big ? Radius::R56 : Radius::R40, g.radius, msg);
    if (big) seen56 = true;
  }
}

// left turns, starting at the first R40 curve
void test_recorded_run_004_fast() { check_layout_run("run_004.csv", SegType::CURVE_L, 2); }
void test_recorded_run_006_slow() { check_layout_run("run_006.csv", SegType::CURVE_L, 2); }
// the other way round (right turns), starting at the R56 curve
void test_recorded_run_016_slow() { check_layout_run("run_016.csv", SegType::CURVE_R, 0); }
void test_recorded_run_017_fast() { check_layout_run("run_017.csv", SegType::CURVE_R, 0); }

// 90 deg R40, one straight piece, 90 deg R40, S, 180 deg R56, S, then through
// a switch's diverging branch (left kink), an R40 piece straightening it (right
// kink) and one straight piece before the R40 curve. Neither single straight
// piece lets the rate go quiet (valley split; the one after the right kink is
// not seen at all), and the kinks must not spoil the R40/R56 split.
// The switch's branch turns ~30 deg left, then ~7.5 deg right (22.5 net); the
// right part is counted in the following right kink.
void test_recorded_run_018_switch() {
  const auto v = replay_file("run_018.csv");
  TEST_ASSERT_TRUE(v.size() >= 25);  // 5 laps (plus the start of the next curve)
  for (size_t i = 0; i < 25; i++) {
    const auto& g = v[i];
    const int k = int(i % 5);  // 0, 1 R40 quarters, 2 R56 half, 3 kink left, 4 kink right
    char msg[96];
    snprintf(msg, sizeof msg, "run_018 curve %u: %d pc, %.1f cm", unsigned(i), g.pieces,
             g.radius_cm);
    TEST_ASSERT_EQUAL_INT_MESSAGE(k < 2 ? 4 : k == 2 ? 8 : 1, g.pieces, msg);
    TEST_ASSERT_EQUAL_MESSAGE(k == 4 ? SegType::CURVE_R : SegType::CURVE_L, g.type, msg);
    TEST_ASSERT_EQUAL_MESSAGE(k >= 3, g.kink, msg);
    if (k < 3 && i >= 1)  // the very first curve has nothing to compare with
      TEST_ASSERT_EQUAL_MESSAGE(k == 2 ? Radius::R56 : Radius::R40, g.radius, msg);
  }
}

// Same layout, but the straight piece sits between the switch and the R40
// straightening piece. The run starts inside the R40 curve; check the two
// full laps from the first switch on, plus the third pass through the switch.
void test_recorded_run_019_switch() {
  const auto v = replay_file("run_019.csv");
  TEST_ASSERT_TRUE(v.size() >= 15);
  for (size_t i = 3; i < 15; i++) {
    const auto& g = v[i];
    const int k = int((i - 3) % 5);  // 0 kink left, 1 kink right, 2, 3 R40 quarters, 4 R56 half
    char msg[96];
    snprintf(msg, sizeof msg, "run_019 curve %u: %d pc, %.1f cm", unsigned(i), g.pieces,
             g.radius_cm);
    TEST_ASSERT_EQUAL_INT_MESSAGE(k < 2 ? 1 : k < 4 ? 4 : 8, g.pieces, msg);
    TEST_ASSERT_EQUAL_MESSAGE(k == 1 ? SegType::CURVE_R : SegType::CURVE_L, g.type, msg);
    TEST_ASSERT_EQUAL_MESSAGE(k < 2, g.kink, msg);
    if (k >= 2) TEST_ASSERT_EQUAL_MESSAGE(k == 4 ? Radius::R56 : Radius::R40, g.radius, msg);
  }
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_bias_calibrated_while_parked);
  RUN_TEST(test_heading_after_calibration);
  RUN_TEST(test_yaw_axis_follows_gravity);
  RUN_TEST(test_heading_with_jittery_timestamps);
  RUN_TEST(test_slow_rotation_is_not_stationary);
  RUN_TEST(test_oval_segments);
  RUN_TEST(test_right_curve_and_kink);
  RUN_TEST(test_slow_kink_detected);
  RUN_TEST(test_bump_is_ignored);
  RUN_TEST(test_r40_vs_r56);
  RUN_TEST(test_single_radius_is_uncertain);
  RUN_TEST(test_manual_laps_with_kinks);
  RUN_TEST(test_auto_lap_closes_on_360);
  RUN_TEST(test_lap_totals_do_not_count_extra_kinks);
  RUN_TEST(test_ring);
  RUN_TEST(test_accel_radius_r40_only);
  RUN_TEST(test_accel_radius_r56_only);
  RUN_TEST(test_accel_radius_cancels_floor_tilt);
  RUN_TEST(test_accel_radius_mixed_pools_separately);
  RUN_TEST(test_accel_radius_invalid_without_signal);
  RUN_TEST(test_recorded_run_004_fast);
  RUN_TEST(test_recorded_run_006_slow);
  RUN_TEST(test_recorded_run_016_slow);
  RUN_TEST(test_recorded_run_017_fast);
  RUN_TEST(test_recorded_run_018_switch);
  RUN_TEST(test_recorded_run_019_switch);
  return UNITY_END();
}
