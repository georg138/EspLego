#include <unity.h>

#include <cmath>
#include <deque>
#include <functional>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "car_sim.h"
#include "zones.h"
#include "feed_stats.h"
#include "fleet.h"
#include "lap_finder.h"
#include "lap_stats.h"
#include "photo_layout.h"
#include "piece_fit.h"
#include "pipeline.h"
#include "replay_csv.h"
#include "segmenter.h"
#include "sim.h"
#include "spsc_ring.h"
#include "station_stop.h"
#include "stop_program.h"
#include "trainlink.h"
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

static void replay_into(Pipeline& p, const char* name, std::vector<Segment>* curves,
                        const std::function<void(const Pipeline&)>& each = nullptr);

static std::vector<Segment> replay_file(const char* name) {
  Pipeline p;
  std::vector<Segment> out;
  replay_into(p, name, &out);
  return out;
}

static void replay_into(Pipeline& p, const char* name, std::vector<Segment>* curves,
                        const std::function<void(const Pipeline&)>& each) {
  std::string path = __FILE__;
  path = path.substr(0, path.find_last_of('/')) + "/../data/" + name;
  // collect as they come: segments() only keeps the most recent ones
  uint32_t seen = p.segment_count();
  const bool ok = replay_csv_file(p, path.c_str(), [&](const Pipeline& q, const Sample&) {
    const auto& segs = q.segments();
    for (uint32_t k = q.segment_count() - seen; k > 0; k--) {
      const auto& g = segs[segs.size() - k];
      if (g.type != SegType::STRAIGHT) curves->push_back(g);
    }
    seen = q.segment_count();
    if (each) each(q);
  });
  TEST_ASSERT_TRUE_MESSAGE(ok, path.c_str());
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

// ---------------- lap_finder ----------------

static Segment mk_curve(int pieces, bool wide = false) {
  Segment g;
  g.type = pieces > 0 ? SegType::CURVE_L : SegType::CURVE_R;
  g.pieces = std::abs(pieces);
  g.angle_deg = pieces * 22.5f;
  g.kink = g.pieces == 1;
  g.radius = wide ? Radius::R56 : Radius::R40;
  g.radius_certain = true;
  return g;
}

void test_lapfinder_finds_lap_and_route_change() {
  LapFinder f;
  const int lap1[] = {4, 4, 8};
  for (int l = 0; l < 3; l++)
    for (int x : lap1) f.on_curve(mk_curve(x, x == 8));
  TEST_ASSERT_TRUE(f.found());
  TEST_ASSERT_EQUAL_INT(3, f.period());
  TEST_ASSERT_EQUAL_INT(1, f.turns());
  TEST_ASSERT_EQUAL_INT(3, f.repeats());
  TEST_ASSERT_EQUAL_STRING("L4 L4 L8w", f.sequence().c_str());
  // switch thrown: the branch adds a left and a right kink
  const int lap2[] = {1, -1, 4, 4, 8};
  f.on_curve(mk_curve(1));
  TEST_ASSERT_FALSE(f.found());
  for (int i = 1; i < 5; i++) f.on_curve(mk_curve(lap2[i], lap2[i] == 8));
  for (int x : lap2) f.on_curve(mk_curve(x, x == 8));
  TEST_ASSERT_TRUE(f.found());
  TEST_ASSERT_EQUAL_INT(5, f.period());
  TEST_ASSERT_EQUAL_STRING("L1k R1k L4 L4 L8w", f.sequence().c_str());
}

void test_lapfinder_needs_whole_turn() {
  LapFinder f;
  for (int i = 0; i < 8; i++) f.on_curve(mk_curve(4));  // L4 repeats, but 90 deg is no lap
  TEST_ASSERT_TRUE(f.found());
  TEST_ASSERT_EQUAL_INT(4, f.period());  // four of them make the circle
}

void test_gyro_scale_learned_from_laps() {
  Pipeline p;
  Sim s;
  s.gyro_gain = 1.012f;
  s.run(p, 2.5f, 0, false);
  for (int l = 0; l < 10; l++) run_track(p, s, {curve(8, 45), {1.5f, 0}, curve(8, 45), {1.5f, 0}});
  TEST_ASSERT_TRUE(p.lapfind.found());
  TEST_ASSERT_TRUE(p.scale_laps() >= 5);
  TEST_ASSERT_FLOAT_WITHIN(0.004f, 1.0f / 1.012f, p.yaw.scale());
  TEST_ASSERT_FLOAT_WITHIN(2.0f, 360.0f, std::fabs(p.lapfind.last_lap_deg()));
}

static void check_found_lap(const char* name, const char* seq, int drop_last = 0) {
  LapFinder f;
  const auto v = replay_file(name);
  for (size_t i = 0; i + drop_last < v.size(); i++) f.on_curve(v[i]);
  TEST_ASSERT_TRUE_MESSAGE(f.found(), name);
  TEST_ASSERT_EQUAL_STRING_MESSAGE(seq, f.sequence().c_str(), name);
}

void test_recorded_laps_found() {
  check_found_lap("run_004.csv", "L4 L4 L8w");
  check_found_lap("run_016.csv", "R8w R4 R4");
  check_found_lap("run_017.csv", "R8w R4 R4");
  // ends with the start of a curve cut short by stopping
  check_found_lap("run_018.csv", "L4 L4 L8w L1k R1k", 1);
}

// ---------------- track_map ----------------

static int curve_count(const TrackMap& m) {
  int n = 0;
  for (const auto& e : m.elems()) n += e.curve;
  return n;
}

void test_map_of_simulated_oval() {
  Pipeline p;
  Sim s;
  s.speed_mps = 0.25f;  // centripetal accel to match, for the radius
  s.run(p, 2.5f, 0, false);
  // 45 deg/s on R40 = 25 cm/s, so 1.5 s of straight = 3 pieces
  for (int l = 0; l < 3; l++) s.run(p, {curve(8, 45), {1.53f, 0}, curve(8, 45), {1.53f, 0}});
  TEST_ASSERT_TRUE(p.map.valid());
  TEST_ASSERT_EQUAL_INT(2, curve_count(p.map));
  for (const auto& e : p.map.elems())
    TEST_ASSERT_EQUAL_INT(e.curve ? 8 : 3, e.pieces);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, p.map.closure_cm());
  // the train is at the end of the straight, where the next curve starts
  float x, y, h;
  TEST_ASSERT_TRUE(p.train_on_map(&x, &y, &h));
  const auto& next = p.map.elems()[p.map.curve_elem((p.lapfind.phase() + 1) % 2)];
  TEST_ASSERT_FLOAT_WITHIN(8.0f, 0.0f, std::hypot(x - next.x, y - next.y));
  TEST_ASSERT_FLOAT_WITHIN(1.0f, next.hdg_deg, h);
}

void test_map_of_recorded_layouts() {
  {
    Pipeline p;
    std::vector<Segment> v;
    replay_into(p, "run_016.csv", &v);
    TEST_ASSERT_TRUE(p.map.valid());
    TEST_ASSERT_EQUAL_INT(3, curve_count(p.map));
    // 3 + 3 + 2 (the middle one fixed by the geometry; slow and fast agree)
    TEST_ASSERT_EQUAL_INT(8, p.map.straight_pieces());
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, p.map.closure_cm());
  }
  {
    // 90 R40, 1 straight, 90 R40, 4, 180 R56, 1, switch, 1, R40 back
    Pipeline p;
    std::vector<Segment> v;
    replay_into(p, "run_019.csv", &v);
    TEST_ASSERT_TRUE(p.map.valid());
    TEST_ASSERT_EQUAL_INT(5, curve_count(p.map));
    // The real layout: 1 inside the R40 180, 5 opposite, 2 before the switch,
    // its R40 piece right behind it (1 + 4 would close too; the centred gaps
    // tell them apart).
    TEST_ASSERT_EQUAL_INT(8, p.map.straight_pieces());
    TEST_ASSERT_TRUE(p.map.closure_cm() < 1.0f);
    // two kinks: the switch and the R40 piece after it
    int kinks = 0, switches = 0;
    for (const auto& e : p.map.elems()) {
      kinks += e.kink;
      switches += e.sw;
    }
    TEST_ASSERT_EQUAL_INT(2, kinks);
    TEST_ASSERT_EQUAL_INT(1, switches);
    // turned so the diameter lies along x: same size as run 18, whose lap
    // starts at a different curve
    TEST_ASSERT_FLOAT_WITHIN(0.5f, p.map.diameter_cm(), p.map.width_cm());
    Pipeline q;
    std::vector<Segment> w;
    replay_into(q, "run_018.csv", &w);
    TEST_ASSERT_TRUE(q.map.valid());
    int qsw = 0;
    for (const auto& e : q.map.elems()) qsw += e.sw;
    TEST_ASSERT_EQUAL_INT(1, qsw);  // its R40 piece reads 30 deg too
  }
}

// ---------------- geometric car simulation ----------------

// The simulated train keeps its speed on straights (CarSim), the real one is
// ~12 % faster there, which the map expects: switch that off for the sim.
static void sim_pipeline(Pipeline& p) {
  TrackMap::Params mp;
  mp.straight_speed_factor = 1.0f;
  p.map.set_params(mp);
}

static void kink_means(const std::deque<Segment>& v, float* l, float* r) {
  float sl = 0, sr = 0;
  int nl = 0, nr = 0;
  for (const auto& g : v)
    if (g.type != SegType::STRAIGHT && g.kink) {
      if (g.type == SegType::CURVE_L) sl += g.angle_deg, ++nl;
      else sr += g.angle_deg, ++nr;
    }
  *l = nl ? sl / nl : 0;
  *r = nr ? sr / nr : 0;
}

// The layouts of runs 18 and 19 as built: one straight next to the switch's
// R40 piece, after it (18) or before it (19).
static TrackPath layout_18_19(bool straight_first, int laps) {
  TrackPath t;
  for (int i = 0; i < laps; i++) {
    t.r40(4).straight(1).r40(4).straight(5).r56(8).straight(2).switch_facing(1);
    if (straight_first) t.straight(1).r40(-1);
    else t.r40(-1).straight(1);
  }
  return t;
}

// The car model reproduces what the real car read through the switch.
void test_carsim_matches_recorded_switch() {
  for (int run = 18; run <= 19; run++) {
    const auto rec = replay_file(run == 18 ? "run_018.csv" : "run_019.csv");
    std::deque<Segment> d(rec.begin(), rec.end());
    float rl, rr;
    kink_means(d, &rl, &rr);
    Pipeline p;
    sim_pipeline(p);
    CarSim c;
    c.ride(p, layout_18_19(run == 19, 3));
    float sl, sr;
    kink_means(p.segments(), &sl, &sr);
    char msg[96];
    snprintf(msg, sizeof msg, "run %d: recorded %.1f / %.1f, simulated %.1f / %.1f", run, rl, rr,
             sl, sr);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(2.0f, rl, sl, msg);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(2.0f, rr, sr, msg);
  }
}

// The figure 8 of run 22, as counted on the track: two switches joined at
// their points in the middle; the upper loop runs through both diverging
// routes (each followed / preceded by an R40 piece straightening it), the
// lower one through both straight routes. Laps start at the junction
// heading right. (These counts close exactly with the switches' S-bends.)
static TrackPath fig8_upper() {
  TrackPath t;
  t.switch_facing(1).r40(-1).straight(1).r40(4).straight(2).r40(4).straight(7).r56(8)
      .r40(-1).switch_trailing(1);
  return t;
}
static TrackPath fig8_lower() {
  TrackPath t;
  t.switch_straight().r40(-8).straight(4).r40(-8).switch_straight();
  return t;
}

static int map_turn_pieces(const TrackMap& m) {
  int n = 0;
  for (const auto& e : m.elems())
    if (e.curve) n += e.turn_deg > 0 ? e.pieces : -e.pieces;
  return n;
}

// Both switches diverging: the junction turns 45 deg but reads ~61 (their
// small opposite bends are shorter than the car), rounds to 3 pieces and the
// lap to 17. The map corrects it to 2 so the drawing turns 360.
void test_figure8_upper_loop() {
  TrackPath t;
  for (int i = 0; i < 5; i++) t.then(fig8_upper());
  t.switch_facing(1).straight(3);  // finish the junction
  Pipeline p;
  sim_pipeline(p);
  CarSim c;
  c.ride(p, t);
  TEST_ASSERT_TRUE(p.lapfind.found());
  TEST_ASSERT_EQUAL_INT(1, p.lapfind.turns());
  TEST_ASSERT_EQUAL_INT(6, p.lapfind.period());  // L4 L8 R1k L3 R1k L4, as run 22
  TEST_ASSERT_TRUE(p.map.valid());
  TEST_ASSERT_EQUAL_INT(16, map_turn_pieces(p.map));
  char msg[64];
  snprintf(msg, sizeof msg, "closure %.1f cm", p.map.closure_cm());
  TEST_ASSERT_TRUE_MESSAGE(p.map.closure_cm() < 6.0f, msg);
}

void test_figure8_lower_loop() {
  TrackPath t;
  for (int i = 0; i < 5; i++) t.then(fig8_lower());
  t.straight(3);
  Pipeline p;
  sim_pipeline(p);
  CarSim c;
  c.ride(p, t);
  TEST_ASSERT_TRUE(p.lapfind.found());
  TEST_ASSERT_EQUAL_INT(-1, p.lapfind.turns());
  TEST_ASSERT_EQUAL_INT(2, p.lapfind.period());
  TEST_ASSERT_TRUE(p.map.valid());
  TEST_ASSERT_EQUAL_INT(-16, map_turn_pieces(p.map));
  TEST_ASSERT_EQUAL_INT(8, p.map.straight_pieces());
  TEST_ASSERT_TRUE(p.map.closure_cm() < 1.0f);
}

// The same lap started elsewhere: "s1 L4 s2" == "L4 s2 s1"-style rotations of the element list.
static bool same_lap(const std::string& a, const std::string& b) {
  if (a.size() != b.size()) return false;
  const std::string bb = b + " " + b;
  return (bb + " ").find(a + " ") != std::string::npos;
}

// Pieces from a drawing of the figure 8 (as from a photo): both loops fitted together, with
// noise, the wrong scale and a shear (a photo not quite from above); the same pieces as the
// track has, in the conventions the learned map uses.
void test_piece_fit_figure8() {
  const char* kUpper = "s7 W8 s0 R1k s0 P2 s0 R1k s1 L4 s2 L4";  // as TrackMap reads the lap
  const char* kLower = "s4 R8 s4 R8";
  struct Case {
    float scale, shear, noise;
  };
  // (noise: independent per cm, more than a photo's skeleton shows after its thinning)
  for (const Case& c : {Case{1.0f, 0.0f, 0.0f}, Case{0.93f, 0.0f, 0.4f}, Case{1.06f, 0.02f, 0.5f},
                        Case{1.0f, 0.03f, 0.3f}}) {
    std::vector<FitPt> marks;
    // the switches' points: both at the junction, where both laps start
    const auto up = drawing(fig8_upper(), c.scale, c.shear, c.noise, 3, {0.5f}, &marks);
    const auto lo = drawing(fig8_lower(), c.scale, c.shear, c.noise, 4);
    const auto r = fit_loops({up, lo}, marks);
    char msg[200];
    snprintf(msg, sizeof msg, "scale %.2f shear %.2f noise %.1f: upper %s / lower %s (k %.3f, rms %.1f %.1f)",
             c.scale, c.shear, c.noise, describe(r[0].map).c_str(), describe(r[1].map).c_str(),
             r[0].scale, r[0].rms_cm, r[1].rms_cm);
    printf("%s\n", msg);
    TEST_ASSERT_TRUE_MESSAGE(r[0].ok && r[1].ok, msg);
    TEST_ASSERT_TRUE_MESSAGE(same_lap(kUpper, describe(r[0].map)), msg);
    TEST_ASSERT_TRUE_MESSAGE(same_lap(kLower, describe(r[1].map)), msg);
    TEST_ASSERT_FLOAT_WITHIN_MESSAGE(0.02f, 1.0f / c.scale, r[0].scale, msg);
    TEST_ASSERT_TRUE_MESSAGE(r[0].closure_cm < 0.5f && r[1].closure_cm < 0.5f, msg);
    TEST_ASSERT_TRUE_MESSAGE(r[0].rms_cm < 2.0f && r[1].rms_cm < 2.0f, msg);
  }
}

// The fitted pieces are the ones the learned map reads from driving the loop.
void test_piece_fit_matches_learned_map() {
  TrackPath t;
  for (int i = 0; i < 5; i++) t.then(fig8_upper());
  t.switch_facing(1).straight(3);
  Pipeline p;
  sim_pipeline(p);
  CarSim c;
  c.ride(p, t);
  std::vector<FitPt> marks;
  const auto r = fit_loop(drawing(fig8_upper(), 1.0f, 0.0f, 0.5f, 5, {0.5f}, &marks), marks);
  printf("learned %s, fitted %s (k %.3f rms %.2f)\n", describe(p.map).c_str(), describe(r.map).c_str(), r.scale, r.rms_cm);
  TEST_ASSERT_TRUE(same_lap(describe(p.map), describe(r.map)));
}

// Switching loops every lap: one switch diverging, one straight at each
// pass, read as a single ~30 deg kink; the figure 8 is one lap turning 0.
void test_figure8_alternating() {
  TrackPath t;
  for (int i = 0; i < 4; i++) t.then(fig8_upper()).then(fig8_lower());
  t.straight(3);
  Pipeline p;
  sim_pipeline(p);
  CarSim c;
  c.ride(p, t);
  TEST_ASSERT_TRUE(p.lapfind.found());
  TEST_ASSERT_EQUAL_INT(0, p.lapfind.turns());
  TEST_ASSERT_EQUAL_INT(9, p.lapfind.period());  // as run 22
  TEST_ASSERT_TRUE(p.map.valid());
  TEST_ASSERT_EQUAL_INT(0, map_turn_pieces(p.map));
  char msg[64];
  snprintf(msg, sizeof msg, "closure %.1f cm", p.map.closure_cm());
  TEST_ASSERT_TRUE_MESSAGE(p.map.closure_cm() < 6.0f, msg);
}

// Run 22, on the figure 8: upper loop only, lower loop only, then switching
// loops every lap. Each phase's lap is found and mapped: the junction through
// both diverging routes (reads ~59, 3 pieces) drawn as 45 deg, the R40 pieces
// next to it not taken for switches; switching shows both switches.
void test_recorded_run_022_figure8() {
  struct Lap {
    int period, turns, pieces, switches, pairs, straights;
    float closure;
  };
  std::vector<Lap> laps;
  uint32_t ll = 0;
  Pipeline p;
  std::vector<Segment> v;
  replay_into(p, "run_022.csv", &v, [&](const Pipeline& q) {
    if (q.lapfind.laps() == ll) return;
    ll = q.lapfind.laps();
    int sw = 0, pairs = 0;
    for (const auto& e : q.map.elems()) {
      sw += e.sw;
      pairs += e.pair;
    }
    laps.push_back({q.lapfind.period(), q.lapfind.turns(), map_turn_pieces(q.map), sw, pairs,
                    q.map.straight_pieces(), q.map.closure_cm()});
  });
  int seen[3] = {0, 0, 0};  // upper, lower, alternating
  for (const auto& l : laps) {
    char msg[96];
    snprintf(msg, sizeof msg, "period %d turns %d pieces %d switches %d closure %.1f", l.period,
             l.turns, l.pieces, l.switches, l.closure);
    const int k = l.turns == 1 ? 0 : l.turns == -1 ? 1 : 2;
    ++seen[k];
    TEST_ASSERT_EQUAL_INT_MESSAGE(k == 0 ? 6 : k == 1 ? 2 : 9, l.period, msg);
    TEST_ASSERT_EQUAL_INT_MESSAGE(16 * l.turns, l.pieces, msg);
    TEST_ASSERT_EQUAL_INT_MESSAGE(k == 2 ? 2 : 0, l.switches, msg);
    TEST_ASSERT_EQUAL_INT_MESSAGE(k == 0 ? 1 : 0, l.pairs, msg);
    TEST_ASSERT_TRUE_MESSAGE(l.closure < 1.0f, msg);
  }
  TEST_ASSERT_TRUE(seen[0] >= 3 && seen[1] >= 3 && seen[2] >= 2);
  // Straight pieces as counted on the track: upper 7 + 2 + 0 + 1, lower
  // 4 + 4, switching 2 + 0 + 1 + 2 + 7 + 0 + 2 + 4. (Two of the switching
  // lap's are drawn swapped: 1 / 1 where they are 0 / 2, same direction.)
  int last[3] = {0, 0, 0};
  for (const auto& l : laps) last[l.turns == 1 ? 0 : l.turns == -1 ? 1 : 2] = l.straights;
  TEST_ASSERT_EQUAL_INT(10, last[0]);
  TEST_ASSERT_EQUAL_INT(8, last[1]);
  TEST_ASSERT_EQUAL_INT(18, last[2]);
}

// ---------------- combined layout ----------------

// Run 22 drives the upper loop, the lower loop, then both by turns. The lower
// loop shares no curve with the upper one: it is placed by the loop NewTrack
// drew for it (see run 27); the switching lap shares curves with both.
void test_layout_combines_run_022() {
  Pipeline p;
  std::vector<Segment> v;
  int placed_after_two = -1;
  replay_into(p, "run_022.csv", &v, [&](const Pipeline& q) {
    if (q.layout.routes().size() == 2 && placed_after_two < 0) placed_after_two = q.layout.placed_count();
  });
  TEST_ASSERT_EQUAL_INT(2, placed_after_two);  // the lower one by its drawn loop
  TEST_ASSERT_EQUAL_INT(3, int(p.layout.routes().size()));
  TEST_ASSERT_EQUAL_INT(3, p.layout.placed_count());
  // The figure 8 is about 1.9 x 1.8 m (the upper loop alone 1.7 x 1.1)
  const float w = p.layout.max_x() - p.layout.min_x(), h = p.layout.max_y() - p.layout.min_y();
  char msg[64];
  snprintf(msg, sizeof msg, "%.0f x %.0f cm", w, h);
  TEST_ASSERT_TRUE_MESSAGE(w > 170 && w < 210 && h > 160 && h < 200, msg);

  // Merged: each piece of track once. The three routes add up to ~15 m; the
  // track itself is the two loops, ~7.3 m. The lower loop (no switches) is
  // drawn whole, the switches' routes only as the branches they add.
  float merged = 0, sum = 0;
  for (const auto& l : p.layout.merged()) merged += std::hypot(l.x1 - l.x0, l.y1 - l.y0);
  for (const auto& r : p.layout.routes()) sum += r.map.length_cm();
  snprintf(msg, sizeof msg, "merged %.0f of %.0f cm", merged, sum);
  TEST_ASSERT_TRUE_MESSAGE(merged > 0.42f * sum && merged < 0.55f * sum, msg);
  int lower = -1;
  for (int r = 0; r < 3; r++)
    if (p.layout.routes()[r].sig == "R8 R8 ") lower = r;
  TEST_ASSERT_TRUE(lower >= 0);
  const TrackMap& lm = p.layout.routes()[lower].map;
  for (int i = 0; i < int(lm.elems().size()); i++)
    for (float t = 0; t <= 1.0f; t += 0.25f) {
      float x, y, hh, dx, dy, dh;
      lm.point_at(i, t, &x, &y, &hh);
      p.layout.to_display(lower, x, y, hh, &dx, &dy, &dh);
      float best = 1e9f;
      for (const auto& l : p.layout.merged())
        best = std::min(best, std::hypot(l.x0 - dx, l.y0 - dy));
      TEST_ASSERT_TRUE(best < 4.0f);  // on a drawn line (samples every 3 cm)
    }
}

// The same with the simulated figure 8: the shared stretches line up, so
// the lower loop drawn on its own lands where the switching lap has it.
void test_layout_combines_simulated_figure8() {
  TrackPath t;
  for (int i = 0; i < 4; i++) t.then(fig8_upper());
  for (int i = 0; i < 4; i++) t.then(fig8_lower());
  for (int i = 0; i < 4; i++) t.then(fig8_upper()).then(fig8_lower());
  t.straight(3);
  Pipeline p;
  sim_pipeline(p);
  CarSim c;
  c.ride(p, t);
  TEST_ASSERT_EQUAL_INT(3, int(p.layout.routes().size()));
  TEST_ASSERT_EQUAL_INT(3, p.layout.placed_count());
  // the lower loop's R40 half circles: their start points in the display
  // frame, as placed alone and as part of the switching lap, coincide
  const TrackLayout& L = p.layout;
  int lo = -1, alt = -1;
  for (int r = 0; r < 3; r++) {
    if (L.routes()[r].sig == "R8 R8 ") lo = r;
    if (L.routes()[r].sig.size() > 20) alt = r;
  }
  TEST_ASSERT_TRUE(lo >= 0 && alt >= 0);
  auto starts = [&](int r) {
    std::vector<std::pair<float, float>> out;
    const auto& E = L.routes()[r].map.elems();
    for (int i = 0; i < int(E.size()); i++)
      if (E[i].curve && E[i].pieces == 8) {
        float x, y, h, dx, dy, dh;
        L.routes()[r].map.point_at(i, 0, &x, &y, &h);
        L.to_display(r, x, y, h, &dx, &dy, &dh);
        out.push_back({dx, dy});
      }
    return out;
  };
  const auto a = starts(lo), b = starts(alt);
  TEST_ASSERT_EQUAL_INT(2, int(a.size()));
  for (const auto& pa : a) {
    float best = 1e9f;
    for (const auto& pb : b) best = std::min(best, std::hypot(pa.first - pb.first, pa.second - pb.second));
    TEST_ASSERT_TRUE(best < 8.0f);
  }
}

// Once all routes of the figure 8 are known, the train is found on them
// right after every junction, also while the switch is thrown irregularly
// and no lap repeats.
void test_locate_on_known_routes() {
  TrackPath t;
  for (int i = 0; i < 4; i++) t.then(fig8_upper());
  for (int i = 0; i < 4; i++) t.then(fig8_lower());
  for (int i = 0; i < 4; i++) t.then(fig8_upper()).then(fig8_lower());
  const char* irregular = "UUDUDDUUUDDDUDU";
  for (const char* q = irregular; *q; q++) t.then(*q == 'U' ? fig8_upper() : fig8_lower());
  t.straight(3);
  Pipeline p;
  sim_pipeline(p);
  CarSim c;
  // count curve ends in the irregular part (after the learning laps)
  int curves = 0, located = 0, lap_found = 0, seen = 0;
  bool learning = true;
  c.ride(p, t, 3.0f, [&](const Pipeline& q) {
    if (learning && q.layout.placed_count() == 3 && !q.lapfind.found()) learning = false;
    if (int(q.segment_count()) == seen) return;
    seen = q.segment_count();
    if (learning || q.segments().back().type == SegType::STRAIGHT) return;
    ++curves;
    located += q.located_route() >= 0;
    lap_found += q.lapfind.found();
  });
  char msg[96];
  snprintf(msg, sizeof msg, "located after %d of %d curves (lap found at %d)", located, curves,
           lap_found);
  TEST_ASSERT_TRUE_MESSAGE(curves > 40, msg);
  TEST_ASSERT_TRUE_MESSAGE(located >= curves - 3, msg);
  TEST_ASSERT_TRUE_MESSAGE(lap_found < curves / 2, msg);  // the lap finder alone would be lost
}

// ---------------- track graph ----------------

static int run_straight_pieces(const TrackGraph::Run& r) {
  float s = 0;
  for (const auto& p : r.pieces)
    if (p.turn_deg == 0) s += p.len_cm;
  return int(std::lround(s / 12.8f));
}

// Run 22's figure 8 as a graph: two switches joined points to points, the
// upper loop between their diverging exits, the lower loop between their
// straight exits; every switch end connected, every run ending at its switch.
void test_graph_of_run_022() {
  Pipeline p;
  std::vector<Segment> v;
  replay_into(p, "run_022.csv", &v);
  const TrackGraph& G = p.layout.graph();
  TEST_ASSERT_EQUAL_INT(2, int(G.switches().size()));
  TEST_ASSERT_EQUAL_INT(-G.switches()[0].side, G.switches()[1].side);
  TEST_ASSERT_TRUE(std::hypot(G.switches()[0].x - G.switches()[1].x,
                              G.switches()[0].y - G.switches()[1].y) < 1.0f);
  TEST_ASSERT_EQUAL_INT(0, G.unexplored());
  int upper = 0, lower = 0, joint = 0;
  for (const auto& r : G.runs()) {
    TEST_ASSERT_FALSE(r.loop);
    TEST_ASSERT_TRUE(r.closure_cm < 2.0f);
    if (r.pieces.empty()) ++joint;
    else if (r.pa == 2 && r.pb == 2) upper = run_straight_pieces(r);
    else if (r.pa == 1 && r.pb == 1) lower = run_straight_pieces(r);
  }
  TEST_ASSERT_EQUAL_INT(1, joint);
  TEST_ASSERT_EQUAL_INT(10, upper);  // 1 + 2 + 7 + 0 as counted (drawn 0 + 2 + 7 + 1)
  TEST_ASSERT_EQUAL_INT(4, lower);   // its top is the two switches' straight routes
}

// The switching lap alone drives every piece: the same graph.
void test_graph_from_switching_lap_only() {
  TrackPath t;
  for (int i = 0; i < 5; i++) t.then(fig8_upper()).then(fig8_lower());
  t.straight(3);
  Pipeline p;
  sim_pipeline(p);
  CarSim c;
  c.ride(p, t);
  TEST_ASSERT_EQUAL_INT(1, int(p.layout.routes().size()));
  const TrackGraph& G = p.layout.graph();
  TEST_ASSERT_EQUAL_INT(2, int(G.switches().size()));
  TEST_ASSERT_EQUAL_INT(3, int(G.runs().size()));
  TEST_ASSERT_EQUAL_INT(0, G.unexplored());
  for (const auto& r : G.runs()) TEST_ASSERT_TRUE(r.closure_cm < 2.0f);
}

// One switch only ever driven through its diverging route (run 19): its
// straight exit is unexplored; a plain loop (run 16) is one loop run.
void test_graph_single_routes() {
  {
    Pipeline p;
    std::vector<Segment> v;
    replay_into(p, "run_019.csv", &v);
    const TrackGraph& G = p.layout.graph();
    TEST_ASSERT_EQUAL_INT(1, int(G.switches().size()));
    TEST_ASSERT_EQUAL_INT(1, int(G.runs().size()));
    TEST_ASSERT_EQUAL_INT(1, G.unexplored());
    TEST_ASSERT_FALSE(G.connected(0, 1));
  }
  {
    Pipeline p;
    std::vector<Segment> v;
    replay_into(p, "run_016.csv", &v);
    const TrackGraph& G = p.layout.graph();
    TEST_ASSERT_EQUAL_INT(0, int(G.switches().size()));
    TEST_ASSERT_EQUAL_INT(1, int(G.runs().size()));
    TEST_ASSERT_TRUE(G.runs()[0].loop);
  }
}

// Following the train on the graph by its heading: learn the figure 8 from
// the switching lap only, then drive the loops in any order, including the
// upper loop alone (never driven as a lap while learning). Where it is sure,
// the run it puts the train on must be the loop it is on.
void test_graph_locator_follows_any_switching() {
  auto len = [](const TrackPath& t) {
    double s = 0;
    for (const auto& g : t.segs) s += g.len_cm;
    return s;
  };
  const TrackPath U = fig8_upper(), D = fig8_lower();
  TrackPath t;
  std::vector<char> lap;
  std::vector<double> start;
  double s0 = 0;
  auto add = [&](const char* seq) {
    for (const char* q = seq; *q; q++) {
      lap.push_back(*q);
      start.push_back(s0);
      s0 += len(*q == 'U' ? U : D);
      t.then(*q == 'U' ? U : D);
    }
  };
  add("UDUDUDUD");
  const double learned = s0;
  add("UUUDDUDDDUUD");
  t.straight(3);
  Pipeline p;
  sim_pipeline(p);
  GraphLocator::Params gp;
  gp.straight_factor = 1.0f;  // as sim_pipeline: the simulated train keeps its speed
  p.gloc.set_params(gp);
  CarSim c;
  long n = 0, sure = 0, right = 0;
  c.ride(p, t, 3.0f, [&](const Pipeline& q) {
    if (c.s_now < learned) return;
    size_t li = 0;
    while (li + 1 < start.size() && start[li + 1] <= c.s_now) li++;
    const double in = c.s_now - start[li], L = len(lap[li] == 'U' ? U : D);
    if (in < 60 || in > L - 60) return;  // not at the junction
    ++n;
    if (!q.gloc.sure()) return;
    ++sure;
    const int r = q.gloc.best_run();
    if (r >= 0) {
      const auto& run = q.layout.graph().runs()[r];
      right += lap[li] == 'U' ? run.pa == 2 : run.pa == 1;
    }
  });
  char msg[96];
  snprintf(msg, sizeof msg, "sure %ld of %ld, right %ld", sure, n, right);
  TEST_ASSERT_TRUE_MESSAGE(sure > n * 7 / 10, msg);
  TEST_ASSERT_TRUE_MESSAGE(right >= sure * 98 / 100, msg);
}

// Run 22 drives the upper loop, then the lower loop, which shares no curves
// with it, so no lap places it until the switching laps. The new track is
// drawn from where the train left the known loop: the trails, while they
// exist, must lie on the lower loop as the final graph has it.
void test_new_track_drawn_before_lap() {
  Pipeline p;
  std::vector<Segment> v;
  std::vector<NewTrack::Trail> seen;  // each trail at its longest
  float most_new = 0;
  GraphLocator early;  // the graph while only the upper loop is known
  replay_into(p, "run_022.csv", &v, [&](const Pipeline& q) {
    if (q.layout.routes().size() == 1 && q.sample_count() % 200 == 0) early = q.gloc;
    for (const auto& t : q.fresh.trails()) {
      if (t.new_cm > most_new) most_new = t.new_cm;
      bool found = false;
      for (auto& s : seen)
        if (s.pts.size() <= t.pts.size() && !s.pts.empty() && s.pts[0].x == t.pts[0].x &&
            s.pts[0].y == t.pts[0].y) {
          s = t;
          found = true;
        }
      if (!found && t.new_cm > 0) seen.push_back(t);
    }
  });
  int pts = 0, on = 0;
  for (const auto& t : seen) {
    if (t.new_cm < 100) continue;
    for (const auto& q : t.pts) {
      if (q.known) continue;
      ++pts;
      // on the lower loop: on the final graph, away from the upper loop
      on += p.gloc.near_track(q.x, q.y, q.h, 25.0f, 30.0f) &&
            !early.near_track(q.x, q.y, q.h, 10.0f, 30.0f);
    }
  }
  char msg[128];
  snprintf(msg, sizeof msg, "trails %d, most new %.0f cm, %d of %d points on the final graph",
           int(seen.size()), most_new, on, pts);
  printf("%s\n", msg);
  TEST_ASSERT_TRUE_MESSAGE(most_new > 200, msg);
  // once the switching laps have placed the lower loop, its trail is gone
  for (const auto& t : p.fresh.trails())
    TEST_ASSERT_FALSE_MESSAGE(t.closed, "the lower loop's trail is still there");
  TEST_ASSERT_TRUE_MESSAGE(on >= pts * 8 / 10, msg);
}

// The layout survives a reboot: saved as text, loaded into a fresh pipeline,
// the same drawing and graph; driving on it, the train is found within
// seconds (no lap needed), and the laps driven add no routes.
void test_layout_saved_and_reloaded() {
  Pipeline a;
  std::vector<Segment> v;
  replay_into(a, "run_022.csv", &v);
  const std::string text = a.save_layout();
  TEST_ASSERT_EQUAL(3, int(a.layout.routes().size()));

  Pipeline b;
  TEST_ASSERT_TRUE(b.load_layout(text));
  TEST_ASSERT_TRUE(b.layout_loaded());
  TEST_ASSERT_EQUAL(3, b.layout.placed_count());
  TEST_ASSERT_EQUAL(int(a.layout.graph().switches().size()), int(b.layout.graph().switches().size()));
  TEST_ASSERT_EQUAL(int(a.layout.graph().runs().size()), int(b.layout.graph().runs().size()));
  TEST_ASSERT_EQUAL(int(a.layout.graph_lines().size()), int(b.layout.graph_lines().size()));
  TEST_ASSERT_FLOAT_WITHIN(0.5f, a.layout.max_x() - a.layout.min_x(), b.layout.max_x() - b.layout.min_x());
  TEST_ASSERT_EQUAL_STRING(text.c_str(), b.save_layout().c_str());

  // where the train really is: run 22 replayed a second time on the learned
  // pipeline (sure 99 % there), every 10 ms
  std::vector<float> TX(12000, 1e9f), TY(12000, 1e9f);
  {
    std::vector<Segment> w2;
    replay_into(a, "run_022.csv", &w2, [&](const Pipeline& q) {
      const int k = int(q.last_t_us() / 10000);
      float x, y, h;
      if (k < 12000 && q.gloc.sure() && q.gloc.best(&x, &y, &h)) TX[k] = x, TY[k] = y;
    });
  }
  double first = -1;
  long n = 0, sure = 0, right = 0;
  std::vector<Segment> w;
  replay_into(b, "run_022.csv", &w, [&](const Pipeline& q) {
    const double t = q.last_t_us() * 1e-6;
    const int k = int(q.last_t_us() / 10000);
    if (q.gloc.sure() && first < 0) first = t;
    if (first < 0 || t > 110 || k >= 12000 || TX[k] > 1e8f) return;
    ++n;
    float x, y, h;
    if (!q.gloc.sure() || !q.gloc.best(&x, &y, &h)) return;
    ++sure;
    right += std::hypot(x - TX[k], y - TY[k]) < 30.0f;
  });
  char msg[128];
  snprintf(msg, sizeof msg, "found after %.1f s, then sure %ld of %ld, right %ld", first, sure, n, right);
  printf("%s\n", msg);
  TEST_ASSERT_TRUE_MESSAGE(first > 0 && first < 15, msg);
  TEST_ASSERT_TRUE_MESSAGE(sure > n * 85 / 100, msg);
  TEST_ASSERT_TRUE_MESSAGE(right >= sure * 97 / 100, msg);
  TEST_ASSERT_EQUAL(3, int(b.layout.routes().size()));
}

// The same route driven the other way round, or read slightly differently
// (a curve misread), is the route already known, not a new one.
void test_layout_knows_reversed_and_misread_routes() {
  Pipeline a;
  std::vector<Segment> v;
  replay_into(a, "run_022.csv", &v);
  TrackLayout& L = a.layout;
  const int n = int(L.routes().size());
  TEST_ASSERT_EQUAL(3, n);
  for (int r = 0; r < n; r++) {
    const TrackMap m = L.routes()[r].map;
    TrackMap rev, back;
    m.reversed(&rev);
    rev.reversed(&back);
    TEST_ASSERT_EQUAL_STRING(TrackLayout::signature(m).c_str(), TrackLayout::signature(back).c_str());
    // the reversed lap closes like the original
    float x0, y0, h0, x1, y1, h1;
    rev.point_at(0, 0, &x0, &y0, &h0);
    rev.point_at(int(rev.elems().size()) - 1, 1, &x1, &y1, &h1);
    TEST_ASSERT_FLOAT_WITHIN(2.0f, m.closure_cm(), std::hypot(x1 - x0, y1 - y0));
    const int seen = L.routes()[r].seen;
    L.add(rev, 1000 + r);
    TEST_ASSERT_EQUAL(n, int(L.routes().size()));
    TEST_ASSERT_EQUAL(seen + 1, L.routes()[r].seen);
  }
  // a misread: a one-piece curve read as a kink or not (same track, other
  // reading); routes without one (the lower loop: two half circles) skipped
  int tried = 0;
  for (int r = 0; r < n; r++) {
    std::string t;
    L.routes()[r].map.save(&t);
    size_t pos = 0;
    bool done = false;
    while (!done && (pos = t.find("\ne 1 ", pos)) != std::string::npos) {
      // "e curve wide kink ..." : flip kink of a curve that is no switch
      int c, w, k, sw, pr, tr, pieces;
      if (sscanf(t.c_str() + pos + 1, "e %d %d %d %d %d %d %d", &c, &w, &k, &sw, &pr, &tr, &pieces) == 7 &&
          !sw && !pr && pieces == 1) {
        const size_t at = pos + 1 + 6;  // "e 1 w " -> kink digit
        t[at] = k ? '0' : '1';
        done = true;
      }
      pos += 1;
    }
    if (!done) continue;
    ++tried;
    TrackMap mis;
    const char* q = t.c_str();
    TEST_ASSERT_TRUE(mis.load(&q));
    TEST_ASSERT_TRUE(TrackLayout::signature(mis) != L.routes()[r].sig);
    L.add(mis, 2000 + r);
    char msg[64];
    snprintf(msg, sizeof msg, "route %d misread added as a new route", r);
    TEST_ASSERT_EQUAL_MESSAGE(n, int(L.routes().size()), msg);
  }
  TEST_ASSERT_TRUE(tried >= 2);
}

// A saved layout that the laps driven do not fit (the track was rebuilt)
// is reported, not quietly extended; a full route list never drops a route
// the layout is built from.
void test_layout_mismatch_and_full() {
  Pipeline a;
  std::vector<Segment> v;
  replay_into(a, "run_022.csv", &v);
  Pipeline b;
  TEST_ASSERT_TRUE(b.load_layout(a.save_layout()));
  bool mismatch = false;
  std::vector<Segment> w;
  replay_into(b, "run_016.csv", &w, [&](const Pipeline& q) { mismatch |= q.layout_mismatch(); });
  TEST_ASSERT_TRUE_MESSAGE(mismatch, "the oval driven on the figure 8's layout");

  // two slots: the lower loop (not placeable yet) makes room for the
  // switching lap, the upper loop stays
  Pipeline c;
  TrackLayout::Params lp;
  lp.max_routes = 2;
  c.layout.set_params(lp);
  std::vector<Segment> u;
  replay_into(c, "run_022.csv", &u);
  TEST_ASSERT_EQUAL(2, c.layout.placed_count());
  TEST_ASSERT_EQUAL_STRING("L2 R1k L4 L4 L8 R1k ", c.layout.routes()[0].sig.c_str());
  // one slot, placed: the lower loop is not added
  Pipeline d;
  lp.max_routes = 1;
  d.layout.set_params(lp);
  bool full = false;
  std::vector<Segment> x;
  replay_into(d, "run_022.csv", &x, [&](const Pipeline& q) { full |= q.layout_full(); });
  TEST_ASSERT_TRUE(full);
  TEST_ASSERT_EQUAL(1, int(d.layout.routes().size()));
  TEST_ASSERT_EQUAL_STRING("L2 R1k L4 L4 L8 R1k ", d.layout.routes()[0].sig.c_str());
}

// Frozen: the layout stays as it is whatever is driven (no routes added, no
// new track, no warnings), and survives a save and load.
void test_frozen_layout() {
  Pipeline a;
  std::vector<Segment> v;
  replay_into(a, "run_022.csv", &v);
  a.set_frozen(true);
  TEST_ASSERT_TRUE(a.frozen());
  Pipeline b;
  TEST_ASSERT_TRUE(b.load_layout(a.save_layout()));
  TEST_ASSERT_TRUE(b.frozen());
  const std::string before = b.layout.save();
  bool warned = false, trails = false;
  std::vector<Segment> w;
  replay_into(b, "run_016.csv", &w, [&](const Pipeline& q) {
    warned |= q.layout_mismatch() || q.layout_full();
    trails |= !q.fresh.trails().empty();
  });
  TEST_ASSERT_FALSE(warned);
  TEST_ASSERT_FALSE(trails);
  TEST_ASSERT_EQUAL_STRING(before.c_str(), b.layout.save().c_str());
  TEST_ASSERT_TRUE(b.gloc.valid());  // still placing the train somewhere on it
  b.set_frozen(false);
  TEST_ASSERT_FALSE(b.frozen());
  Pipeline c;  // nothing to freeze
  c.set_frozen(true);
  TEST_ASSERT_FALSE(c.frozen());
}


void test_station_distance_on_run_022() {
  Pipeline a;
  std::vector<Segment> v;
  replay_into(a, "run_022.csv", &v);
  a.set_frozen(true);
  // the station: where the train is (sure) half way through a replay
  Pipeline b;
  TEST_ASSERT_TRUE(b.load_layout(a.save_layout()));
  float sx = 0, sy = 0;
  bool got = false;
  int n = 0;
  std::vector<Segment> w;
  replay_into(b, "run_022.csv", &w, [&](const Pipeline& q) {
    float h;
    if (++n > 20000 && !got && q.gloc.sure() && q.gloc.best(&sx, &sy, &h)) got = true;
  });
  TEST_ASSERT_TRUE(got);
  Pipeline c;
  TEST_ASSERT_TRUE(c.load_layout(a.save_layout()));
  c.set_station(sx, sy);
  Pipeline d;  // saved with the layout
  TEST_ASSERT_TRUE(d.load_layout(c.save_layout()));
  TEST_ASSERT_TRUE(d.has_station());
  TEST_ASSERT_FLOAT_WITHIN(0.1f, sx, d.station_x());
  // replayed again: the distance counts down as the train runs towards it
  float last = 0;
  bool have_last = false;
  int down = 0, up = 0, near = 0, passed = 0, k = 0;
  std::vector<Segment> u;
  replay_into(d, "run_022.csv", &u, [&](const Pipeline& q) {
    if (++k % 50) return;  // every 0.25 s
    float dist;
    if (!q.station_distance(&dist)) {
      have_last = false;
      return;
    }
    if (std::fabs(dist) < 10) ++near;
    if (have_last && last > 0 && last < 30 && dist < 0) ++passed;
    if (have_last && std::fabs(dist - last) < 60 && std::fabs(dist - last) > 0.5f) {
      if (dist < last) ++down;
      else ++up;
    }
    last = dist;
    have_last = true;
  });
  printf("station: down %d up %d near %d passed %d\n", down, up, near, passed);
  TEST_ASSERT_GREATER_THAN(0, near);
  TEST_ASSERT_GREATER_THAN(0, passed);
  TEST_ASSERT_GREATER_THAN(9 * up, down);
}

// A train on a 1000 cm loop with stops at fixed places (1 % = 1 cm/s,
// coasting at 20 cm/s^2).
struct LoopStops : StopSource {
  struct S {
    float at;
    int key;
  };
  std::vector<S> stops;
  float x = 0;
  bool sure = true;
  bool enabled(const StopRules& r, int key) const {
    if (key == kStationKey) return r.station;
    return key % 3 == 0 ? r.split : r.trail;
  }
  bool stop_distance(const StopRules& r, int key, float* d) const override {
    if (!sure) return false;
    for (const S& s : stops) {
      if (s.key != key || !enabled(r, key)) continue;
      float v = std::fmod(s.at - x + 1000.0f, 1000.0f);
      if (v > 900) v -= 1000;  // just passed: negative
      *d = v;
      return true;
    }
    return false;
  }
  bool next_stop(const StopRules& r, int skip, float* d, int* key) const override {
    if (!sure) return false;
    bool have = false;
    for (const S& s : stops) {
      if (s.key == skip || !enabled(r, s.key)) continue;
      const float v = std::fmod(s.at - x + 1000.0f, 1000.0f);
      if (!have || v < *d) {
        *d = v;
        *key = s.key;
        have = true;
      }
    }
    return have;
  }
};

// Drives `secs` seconds; the keys stopped at, in order, and the last errors.
std::vector<int> drive_loop(StopProgram& p, LoopStops& src, const StopRules& r, float secs,
                            float* last_err = nullptr) {
  std::vector<int> keys;
  float v = 0;
  const float dt = 0.01f;
  int stops = p.stop().stops();
  for (int i = 0; i < int(secs / dt); i++) {
    const int key = p.key();
    const int tgt = p.update(dt, src, r, v < 0.5f, 40);
    if (tgt > 0) v = float(tgt);
    else v = std::max(0.0f, v - 20 * dt);
    src.x = std::fmod(src.x + v * dt, 1000.0f);
    if (p.stop().stops() > stops) {
      stops = p.stop().stops();
      keys.push_back(key);
      if (last_err) *last_err = p.stop().last_error_cm();
    }
  }
  return keys;
}

void test_station_stop_learns_coasting() {
  StopProgram p;
  LoopStops src;
  src.stops = {{500, kStationKey}};
  StopRules r;
  r.station = true;
  float last_err = 99;
  const auto keys = drive_loop(p, src, r, 200, &last_err);
  printf("station stop: %d stops, last error %.1f cm, coast %.1f cm\n", int(keys.size()), last_err,
         p.stop().coast_cm());
  TEST_ASSERT_GREATER_OR_EQUAL(4, int(keys.size()));
  TEST_ASSERT_FLOAT_WITHIN(1.5f, 0.0f, last_err);
  TEST_ASSERT_FLOAT_WITHIN(1.5f, 15.0f * 15.0f / 40.0f, p.stop().coast_cm());
  // unsure while approaching: crawls, then gives up and cruises on
  StationStop u;
  const float dt = 0.01f;
  TEST_ASSERT_EQUAL(40, u.update(dt, true, 300, false, 40));
  TEST_ASSERT_LESS_THAN(40, u.update(dt, true, 40, false, 40));
  TEST_ASSERT_EQUAL(15, u.update(dt, false, 0, false, 40));
  TEST_ASSERT_EQUAL(40, u.update(3.0f, false, 0, false, 40));
}

void test_stops_before_switches() {
  // a split (switch 0's points end) and a trail (switch 1's exit 1) only
  // 30 cm apart, and the station
  LoopStops src;
  src.stops = {{200, 0}, {230, 4}, {500, kStationKey}};
  StopRules all;
  all.station = all.split = all.trail = true;
  StopProgram p;
  float err = 99;
  const auto keys = drive_loop(p, src, all, 300, &err);
  printf("stops:");
  for (int k : keys) printf(" %d", k);
  printf(" (last error %.1f cm)\n", err);
  TEST_ASSERT_GREATER_OR_EQUAL(9, int(keys.size()));
  for (size_t i = 0; i < keys.size(); i++) {  // in order round the loop, none twice
    const int want[3] = {0, 4, kStationKey};
    TEST_ASSERT_EQUAL(want[i % 3], keys[i]);
  }
  TEST_ASSERT_FLOAT_WITHIN(2.0f, 0.0f, err);
  // split only: just switch 0, once a lap
  StopRules split;
  split.split = true;
  StopProgram q;
  src.x = 0;
  const auto ks = drive_loop(q, src, split, 200);
  TEST_ASSERT_GREATER_OR_EQUAL(3, int(ks.size()));
  for (int k : ks) TEST_ASSERT_EQUAL(0, k);
  // unsure: no stops at all
  StopProgram u;
  src.sure = false;
  TEST_ASSERT_EQUAL(0, int(drive_loop(u, src, all, 100).size()));
}

void test_switch_distance_on_run_022() {
  Pipeline a;
  std::vector<Segment> v;
  replay_into(a, "run_022.csv", &v);
  a.set_frozen(true);
  TEST_ASSERT_GREATER_THAN(0, int(a.layout.graph().switches().size()));
  Pipeline b;
  TEST_ASSERT_TRUE(b.load_layout(a.save_layout()));
  // replayed again: the distance to the next switch counts down, and the
  // train reaches split and trail ends
  int k = 0, down = 0, up = 0, near_split = 0, near_trail = 0, changes = 0;
  float last = 0;
  int last_node = -1;
  std::vector<Segment> u;
  replay_into(b, "run_022.csv", &u, [&](const Pipeline& q) {
    if (++k % 50 || !q.gloc.sure()) {
      if (k % 50 == 0) last_node = -1;
      return;
    }
    float d = 0;
    int node = -1;
    if (!q.gloc.distance_to_switch(2000, true, true, 0, -1, -1, &d, &node)) {
      last_node = -1;
      return;
    }
    if (d < 10) ++(node % 3 == 0 ? near_split : near_trail);
    if (node == last_node && std::fabs(d - last) > 0.5f) {
      if (d < last) ++down;
      else ++up;
    } else if (last_node >= 0) {
      ++changes;
    }
    last = d;
    last_node = node;
  });
  printf("switch: down %d up %d, near split %d trail %d, next switch changed %d\n", down, up,
         near_split, near_trail, changes);
  TEST_ASSERT_GREATER_THAN(0, near_split);
  TEST_ASSERT_GREATER_THAN(0, near_trail);
  TEST_ASSERT_GREATER_THAN(9 * up, down);
}


// Run 26: the figure 8 of run 22 driven the other way round: the upper loop
// (clockwise now), then the lower one. The junction's piece must come off
// the junction (not the R56 behind it, which reads short now), so the lap
// closes; the lower loop is drawn once, beside the junction away from the
// R56, and followed there, not taken for the upper loop driven backwards.
void test_figure8_reversed_run_026() {
  Pipeline p;
  std::vector<Segment> v;
  uint32_t ll = 0;
  float worst = 0;
  int upper = 0, lower = 0;
  float r56_y = 0;  // the R56's side of the junction (sign of its y)
  bool loop_side_ok = true, followed = false;
  size_t max_trails = 0;
  replay_into(p, "run_026.csv", &v, [&](const Pipeline& q) {
    const double t = q.last_t_us() / 1e6 - 1.5;
    if (q.lapfind.laps() != ll) {
      ll = q.lapfind.laps();
      worst = std::max(worst, q.map.closure_cm());
      if (q.lapfind.period() == 6) {
        ++upper;
        TEST_ASSERT_EQUAL_STRING("L1k R2 L1k R8 R4 R4 ", TrackLayout::signature(q.map).c_str());
        for (const auto& e : q.map.elems())
          if (e.curve && e.wide) r56_y = e.y - 50;  // it runs away from y = 0 on that side
      } else if (q.lapfind.period() == 2) {
        ++lower;
      }
    }
    if (t > 46 && t < 79) {  // on the lower loop (the train stops at ~80 s)
      max_trails = std::max(max_trails, q.fresh.trails().size());
      float x, y, h;
      if (q.fresh.off() && q.fresh.pose(&x, &y, &h) && std::fabs(x - 60) < 40 && std::fabs(y) > 40 &&
          (y > 0) == (r56_y > 0))
        loop_side_ok = false;  // drawn over the upper loop's R56
      if (q.fresh.state() == NewTrack::LOOP) followed = true;
      // no stops planned from a look-alike place while off the graph
      float d;
      if (q.fresh.off()) TEST_ASSERT_FALSE(q.station_distance(&d));
    }
  });
  printf("run 26: upper %d lower %d laps, worst closure %.1f cm, trails %d, followed %d\n", upper,
         lower, worst, int(max_trails), followed);
  TEST_ASSERT_GREATER_OR_EQUAL(2, upper);
  TEST_ASSERT_GREATER_OR_EQUAL(3, lower);
  TEST_ASSERT_TRUE(worst < 1.0f);
  TEST_ASSERT_TRUE(followed);
  TEST_ASSERT_EQUAL_INT(1, int(max_trails));
  TEST_ASSERT_TRUE(loop_side_ok);
  // MAP's CLEAR: the map is gone (also from the saved text), the gyro
  // calibration stays
  const uint32_t ver = p.layout_version();
  p.clear_map();
  TEST_ASSERT_TRUE(p.layout_version() != ver);  // saved again (empty)
  TEST_ASSERT_FALSE(p.map.valid());
  TEST_ASSERT_EQUAL_INT(0, int(p.layout.routes().size()));
  TEST_ASSERT_EQUAL_INT(0, int(p.fresh.trails().size()));
  TEST_ASSERT_FALSE(p.gloc.valid());
  TEST_ASSERT_TRUE(p.yaw.calibrated());
  Pipeline q;
  q.load_layout(p.save_layout());
  TEST_ASSERT_EQUAL_INT(0, int(q.layout.routes().size()));
}


// Run 27: the reversed figure 8 again, upper loop, then the lower one, back
// and forth, but never the lap through both by turns twice: the lower loop
// shares no curve with the upper one. It is placed by the loop NewTrack drew
// for it, snapped onto the junction: the same graph as run 22's.
static void check_figure8_graph(const TrackGraph& G) {
  TEST_ASSERT_EQUAL_INT(2, int(G.switches().size()));
  TEST_ASSERT_TRUE(std::hypot(G.switches()[0].x - G.switches()[1].x,
                              G.switches()[0].y - G.switches()[1].y) < 1.0f);
  TEST_ASSERT_EQUAL_INT(0, G.unexplored());
  int upper = 0, lower = 0, joint = 0;
  for (const auto& r : G.runs()) {
    TEST_ASSERT_FALSE(r.loop);
    TEST_ASSERT_TRUE(r.closure_cm < 2.0f);
    if (r.pieces.empty()) ++joint;
    else if (r.pa == 2 && r.pb == 2) ++upper;
    else if (r.pa == 1 && r.pb == 1) ++lower;
  }
  TEST_ASSERT_EQUAL_INT(1, joint);
  TEST_ASSERT_EQUAL_INT(1, upper);
  TEST_ASSERT_EQUAL_INT(1, lower);
}

void test_lower_loop_placed_by_trail_run_027() {
  Pipeline p;
  std::vector<Segment> v;
  double placed_at = 0;
  int sure_after = 0, checks = 0;
  replay_into(p, "run_027.csv", &v, [&](const Pipeline& q) {
    const double t = q.last_t_us() / 1e6 - 1.5;
    if (!placed_at && q.layout.placed_count() == 2) placed_at = t;
    if (placed_at && t > placed_at + 2 && q.sample_count() % 200 == 0) {
      ++checks;
      sure_after += q.gloc.sure();
    }
  });
  printf("run 27: both loops placed at %.1f s, sure %d of %d s after\n", placed_at, sure_after, checks);
  TEST_ASSERT_TRUE(placed_at > 0 && placed_at < 50);  // the lower loop's first lap: 48.5 s
  check_figure8_graph(p.layout.graph());
  TEST_ASSERT_GREATER_THAN(checks / 2, sure_after);
  // saved and loaded: placed by its guide again
  Pipeline r;
  TEST_ASSERT_TRUE(r.load_layout(p.save_layout()));
  TEST_ASSERT_EQUAL_INT(2, r.layout.placed_count());
  check_figure8_graph(r.layout.graph());
}


// The map saved on the CoreS3 (2026-12-09): the figure 8's upper loop read
// with a curve piece moved (+22.5 -67.5 +22.5 ... -157.5 instead of +22.5
// -45 +22.5 ... -180), so its two switches 61 cm apart instead of toe to
// toe. Laps read right only counted as misreads of it; now kReplaceAfter
// of them in a row replace it.
void test_wrong_route_replaced_by_repeated_laps() {
  std::string path = __FILE__;
  path = path.substr(0, path.find_last_of('/')) + "/../data/layout_wrong_switches.txt";
  FILE* f = fopen(path.c_str(), "r");
  TEST_ASSERT_NOT_NULL(f);
  std::string txt;
  char b[512];
  size_t n;
  while ((n = fread(b, 1, sizeof b, f)) > 0) txt.append(b, n);
  fclose(f);
  Pipeline p;
  TEST_ASSERT_TRUE(p.load_layout(txt));
  auto apart = [](const TrackGraph& G) {
    return G.switches().size() == 2 ? std::hypot(G.switches()[0].x - G.switches()[1].x,
                                                 G.switches()[0].y - G.switches()[1].y)
                                    : -1.0f;
  };
  printf("wrong map: switches %.1f cm apart\n", apart(p.layout.graph()));
  TEST_ASSERT_TRUE(apart(p.layout.graph()) > 40);
  std::vector<Segment> v;
  double fixed_at = 0;
  replay_into(p, "run_033.csv", &v, [&](const Pipeline& q) {
    const float d = apart(q.layout.graph());
    if (!fixed_at && d >= 0 && d < 1) fixed_at = q.last_t_us() / 1e6 - 1.5;
  });
  printf("end: apart %.1f, gyro scale %.4f\n", apart(p.layout.graph()), p.yaw.scale());
  printf("run 33 on it: switches toe to toe from %.1f s, %d route(s), seen %d\n", fixed_at,
         int(p.layout.routes().size()), p.layout.routes()[0].seen);
  TEST_ASSERT_TRUE(fixed_at > 0);
  TEST_ASSERT_EQUAL_INT(1, int(p.layout.routes().size()));
  TEST_ASSERT_EQUAL_INT(1, p.layout.placed_count());
  TEST_ASSERT_TRUE(apart(p.layout.graph()) < 1);
}

// A loop with switches (the simulated figure 8, both loops in turn) in
// AUTO with TRAIL stops: learn the layout and the speed model (the cruise
// alternates 30/50 % so it gets slope and offset), then let the stop program
// drive: ramp down to the crawl before each trailing switch, stop, wait,
// accelerate on. The train's true speed is 1.1 x % - 6 cm/s, following the
// setting with 0.6 s lag. Measured against the car's true position:
//  - drift: how far the map position moves while the train stands;
//  - ramp: from where the slow-down starts until the train stands, the
//    distance the map position moved along the track against the distance
//    really driven (the worst difference);
//  - accel: the same from the standstill until the train is back at cruise;
//  - gaps: how far before the switch the train really stood.
struct SwitchStops {
  int stops = 0, ramps = 0, accels = 0, unsure = 0;
  double drift = 0, ramp = 0, accel = 0;
  std::vector<double> gaps;
};
static SwitchStops run_switch_stops(bool use_drive, bool stop = true) {
  const TrackPath U = fig8_upper(), D = fig8_lower();
  // lengths as CarSim lays the path out (each segment in whole 0.1 cm steps)
  auto len = [](const TrackPath& t) {
    double L = 0;
    for (const auto& g : t.segs)
      for (double d = 0; d < g.len_cm; d += 0.1) L += 0.1;
    return L;
  };
  TrackPath sw_u, sw_d;
  sw_u.switch_trailing(1);
  sw_d.switch_straight();
  TrackPath t;
  std::vector<double> trail_at;  // where each trailing switch starts (true s)
  double s_end = 0;
  const int kLearn = 4, kLaps = 6;
  for (int i = 0; i < kLearn + kLaps; i++) {
    t.then(U);
    s_end += len(U);
    trail_at.push_back(s_end - len(sw_u));
    t.then(D);
    s_end += len(D);
    trail_at.push_back(s_end - len(sw_d));
  }
  t.straight(3);
  const double learn_end = kLearn * (len(U) + len(D));

  Pipeline p;
  sim_pipeline(p);
  GraphLocator::Params gp;
  gp.straight_factor = 1.0f;
  p.gloc.set_params(gp);
  NewTrack::Params np;
  np.straight_factor = 1.0f;
  p.fresh.set_params(np);
  StopRules rules;
  rules.trail = stop;
  rules.wait_switch_s = 3;
  StopProgram prog;
  prog.stop().set_wait(rules.wait_switch_s);

  auto truth_v = [](double pct) { return pct < 6 ? 0.0 : 1.1 * pct - 6; };
  CarSim c;
  int pct = 30;
  c.speed_cms = truth_v(pct);
  const double dt = 1.0 / c.sim.rate_hz;
  SwitchStops out;
  bool active = false;
  // a reference point on the map and where the car truly was then
  enum { NONE, RAMP, ACCEL } meas = NONE;
  float rx = 0, ry = 0;
  double rs = 0;
  bool standing = false;
  float sx = 0, sy = 0;
  auto prev_state = StationStop::CRUISE;
  c.ride(p, t, 3.0f, [&](const Pipeline& q) {
    Pipeline& w = const_cast<Pipeline&>(q);
    if (!active) {
      // learning: alternate the cruise per loop
      pct = (int(c.s_now / len(U)) % 2) ? 50 : 30;
      active = c.s_now > learn_end && q.gloc.sure() && (q.speed.ready() || !use_drive) &&
               q.layout.graph().switches().size() == 2;
    } else {
      pct = prog.update(float(dt), q, rules, q.yaw.stationary(), 40);
      const auto st = prog.stop().state();
      float x, y, h;
      const bool have = q.gloc.best(&x, &y, &h);
      if (st == StationStop::APPROACH && prev_state == StationStop::CRUISE && have)
        meas = RAMP, rx = x, ry = y, rs = c.s_now;
      prev_state = st;
      // standing: the map position must not move
      if (c.speed_cms < 0.05 && have) {
        if (!standing) {
          standing = true, sx = x, sy = y;
          if (meas == RAMP) ++out.ramps;
          meas = NONE;
          for (double a : trail_at)  // the true gap to the switch ahead
            if (a > c.s_now - 5) {
              out.gaps.push_back(a - c.s_now);
              break;
            }
          ++out.stops;
        }
        out.drift = std::max(out.drift, double(std::hypot(x - sx, y - sy)));
      } else if (standing && c.speed_cms > 0.05) {
        standing = false;
        meas = ACCEL, rx = sx, ry = sy, rs = c.s_now;
      }
      // without stops: the same stretch, from where it would have stood
      if (!stop && have && meas == NONE)
        for (double a : trail_at)
          if (c.s_now >= a - 8 && c.s_now < a - 8 + 0.5) meas = ACCEL, rx = x, ry = y, rs = c.s_now;
      // the locator unsure (its best guess may jump): that measurement ends
      if (meas != NONE && !q.gloc.sure()) meas = NONE, ++out.unsure;
      // how far the map position moved along the track from the reference
      // (behind; or a hair ahead of it, right at the start)
      float back = 1e9f, ahead = 1e9f;
      if (meas != NONE && have) {
        const bool hb = q.gloc.distance_to(rx, ry, -1, 1000, &back, 2.0f);
        const bool ha = q.gloc.distance_to(rx, ry, +1, 1000, &ahead, 2.0f);
        if (hb || ha) {
          const double moved = (hb && (!ha || std::fabs(back) <= std::fabs(ahead))) ? std::fabs(back)
                                                                                    : -std::fabs(ahead);
          const double e = std::fabs(moved - (c.s_now - rs));
          double& worst = meas == RAMP ? out.ramp : out.accel;
          worst = std::max(worst, e);
        }
      }
      if (meas == ACCEL && c.s_now - rs > 60) meas = NONE, ++out.accels;  // the next 60 cm
    }
    w.set_drive(use_drive, pct);
    c.speed_cms += (truth_v(pct) - c.speed_cms) * std::min(1.0, dt / 0.6);
  });
  TEST_ASSERT_TRUE(active);
  return out;
}

void test_auto_stops_at_switch_simulated() {
  const SwitchStops a = run_switch_stops(true), b = run_switch_stops(false),
                    n = run_switch_stops(true, false);
  printf("switch stops: no stops, the 60 cm after each stop point: along-track error %.1f cm (%d, "
         "%d unsure)\n", n.accel, n.accels, n.unsure);
  for (const SwitchStops* r : {&a, &b}) {
    printf("switch stops %s: %d stops, map drift standing %.2f cm, along-track error slowing "
           "%.1f cm (%d), accelerating %.1f cm (%d), %d unsure; stood before the switch:",
           r == &a ? "by setting" : "by curves ", r->stops, r->drift, r->ramp, r->ramps,
           r->accel, r->accels, r->unsure);
    for (double g : r->gaps) printf(" %.1f", g);
    printf("\n");
  }
  TEST_ASSERT_GREATER_OR_EQUAL(10, a.stops);  // one per loop
  TEST_ASSERT_GREATER_OR_EQUAL(8, a.ramps);
  TEST_ASSERT_GREATER_OR_EQUAL(8, a.accels);
  TEST_ASSERT_EQUAL_INT(0, a.unsure);
  TEST_ASSERT_TRUE(a.drift < 0.5);
  TEST_ASSERT_TRUE(a.ramp < 3.0);
  // accelerating: as good as cruising through the same stretch (the rest is
  // the locator's usual correction at the switch's first bend)
  TEST_ASSERT_TRUE(a.accel < n.accel + 1.5);
  // by the last curve's speed alone the train runs on along the map while it stands
  TEST_ASSERT_TRUE(b.drift > 20);
  for (double g : a.gaps) TEST_ASSERT_TRUE(g > 5 && g < 17);  // aim: 10 cm (gap_cm)
}

// A hub as the controller reports it: min/max 10/70 % of a full 9 V, the
// battery at mv. The coordinator maps and scales like the controller would.
static trainlink::HubState hub_at(float mv) {
  trainlink::HubState h;
  h.battery_mv = uint16_t(mv);
  h.full_mv = 9000;
  h.min_power = 10;
  h.max_power = 70;
  return h;
}
static float level_at(int request, const trainlink::HubState& h) {
  return trainlink::motor_level(trainlink::power_for_request(request, h), h.battery_mv);
}

// Learned by the motor level at a full battery, the model still holds when the
// battery has sagged past what the battery scaling can make up for; by the
// bare setting it would not.
void test_speed_follows_battery() {
  // the train: speed proportional to the motor voltage above a stall voltage
  auto truth = [](float level) { return std::max(0.0f, 1.1f * level - 4.0f); };
  SpeedModel by_level, by_pct;
  const trainlink::HubState full = hub_at(9000);
  for (int i = 0; i < 12; i++) {
    const int pct = 25 + 15 * (i % 4);
    const float lv = level_at(pct, full);
    by_level.learn(lv, truth(lv));
    by_pct.learn(float(pct), truth(lv));
  }
  // 5.5 V: max power 70 % of 9 V would need 115 %; the top settings saturate
  const trainlink::HubState low = hub_at(5500);
  TEST_ASSERT_EQUAL(100, trainlink::power_for_request(100, low));
  for (int pct : {25, 55, 70, 100}) {
    const float lv = level_at(pct, low);
    const float v = truth(lv);
    printf("battery 5.5 V, %d %%: true %.1f, by level %.1f, by setting %.1f cm/s\n", pct, v,
           by_level.predict(lv), by_pct.predict(float(pct)));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, v, by_level.predict(lv));
  }
  // at 100 % the bare setting overshoots (the scaling ran out)
  TEST_ASSERT_TRUE(by_pct.predict(100) > truth(level_at(100, low)) + 5);
}

void test_replay_csv_edges() {
  Pipeline p;
  TEST_ASSERT_FALSE(replay_csv_file(p, "/nonexistent/run.csv"));
  FILE* f = tmpfile();
  fputs("#drv,0,1,50\n", f);
  rewind(f);
  TEST_ASSERT_FALSE(replay_csv(p, f));  // no samples
  fclose(f);
  // a "#cal" line stands in for the parked second; steps see every sample
  f = tmpfile();
  fputs("#cal,0,0,0,0,0,1\n", f);
  for (int i = 0; i < 10; i++) fprintf(f, "%d,0,0,0,0,0,1\n", i * 5000);
  rewind(f);
  int n = 0;
  TEST_ASSERT_TRUE(replay_csv(p, f, [&](const Pipeline&, const Sample&) { n++; }));
  fclose(f);
  TEST_ASSERT_EQUAL_INT(10, n);
}

void test_speed_model_fit() {
  // true v = 0.9 * pct - 6, noisy, at three settings
  SpeedModel m;
  uint32_t rng = 12345;
  auto noise = [&]() { rng = rng * 1664525u + 1013904223u; return ((rng >> 8) / float(1 << 24) - 0.5f) * 2.0f; };
  const int set[3] = {30, 50, 70};
  for (int i = 0; i < 30; i++) {
    const float pct = float(set[i % 3]);
    m.learn(pct, 0.9f * pct - 6 + noise());
  }
  printf("speed model: k %.3f c %.2f\n", m.k(), m.c());
  TEST_ASSERT_TRUE(m.ready());
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.9f, m.k());
  TEST_ASSERT_FLOAT_WITHIN(2.0f, -6.0f, m.c());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, m.predict(0));
  // one setting only: through the origin
  SpeedModel one;
  for (int i = 0; i < 5; i++) one.learn(40, 38);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 38.0f / 40, one.k());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, one.c());
  // the train gets 20 % slower (battery): followed within ~20 samples
  for (int i = 0; i < 20; i++) {
    const float pct = float(set[i % 3]);
    m.learn(pct, 0.8f * (0.9f * pct - 6));
  }
  TEST_ASSERT_FLOAT_WITHIN(2.0f, 0.8f * (0.9f * 50 - 6), m.predict(50));
  // saved and loaded
  SpeedModel r;
  TEST_ASSERT_TRUE(r.load(m.save()));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, m.predict(50), r.predict(50));
  // the lag: half way after ~0.42 s (tau 0.6)
  SpeedModel g;
  g.load(m.save());
  for (int i = 0; i < 84; i++) g.step(0.005f, 50);
  TEST_ASSERT_FLOAT_WITHIN(3.0f, 25.0f, g.lagged_pct());
}

// An oval at 40 % (1 % = 1 cm/s; the train follows the setting with a lag),
// a reference place set where the locator is sure, then on a straight: slow
// to 15 %, stop for 3 s, go on. With the setting fed in (the model learned
// from the curves) the locator's distance to the reference stays right;
// with only the last curve's speed it runs on.
static float drive_speed_error(bool use_drive, float* model_v40) {
  const TrackPath lap = layout_18_19(false, 1);  // not symmetric: the locator gets sure
  double L = 0;
  for (const auto& g : lap.segs) L += g.len_cm;
  TrackPath t;
  for (int i = 0; i < 8; i++) t.then(lap);
  Pipeline p;
  sim_pipeline(p);
  GraphLocator::Params gp;
  gp.straight_factor = 1.0f;
  p.gloc.set_params(gp);
  NewTrack::Params np;
  np.straight_factor = 1.0f;
  p.fresh.set_params(np);
  CarSim c;
  c.speed_cms = 40;
  // the 5-piece straight runs from 113 to 177 cm into the lap
  const double s_ref = 3 * L + 250, slow_at = 5 * L + 118, stop_at = 5 * L + 150;
  int pct = 40, phase = 0;  // 0 cruise, 1 slow, 2 stopped, 3 again
  double stop_t = 0, now = 0;
  float err = 1e9f;
  bool ref = false;
  const double dt = 1.0 / c.sim.rate_hz;
  c.ride(p, t, 3.0f, [&](const Pipeline& q) {
    Pipeline& w = const_cast<Pipeline&>(q);
    now += dt;
    if (!ref && c.s_now >= s_ref) {
      float x, y, h;
      TEST_ASSERT_TRUE_MESSAGE(q.gloc.sure() && q.gloc.best(&x, &y, &h), "sure at the reference");
      w.set_station(x, y);
      ref = true;
    }
    if (phase == 0 && c.s_now >= slow_at) phase = 1, pct = 15;
    if (phase == 1 && c.s_now >= stop_at) phase = 2, pct = 0, stop_t = now;
    if (phase == 2 && now - stop_t > 3.0) {
      // where the locator has it, ahead or behind (also beyond the station's range)
      float a = 0, b = 0;
      const bool ha = q.gloc.distance_to(q.station_x(), q.station_y(), +1, 2000, &a);
      const bool hb = q.gloc.distance_to(q.station_x(), q.station_y(), -1, 2000, &b);
      const double truth = s_ref + 2 * L - c.s_now;  // the reference, two laps on
      if (ha) err = float(std::fabs(a - truth));
      if (hb) err = std::min(err, float(std::fabs(-b - truth)));
      phase = 3, pct = 40;
    }
    if (use_drive) w.set_drive(true, pct);
    c.speed_cms += (pct - c.speed_cms) * std::min(1.0, dt / 0.6);  // the train's lag
  });
  if (model_v40) *model_v40 = p.speed.ready() ? p.speed.predict(40) : 0;
  return err;
}

// Laps at 40 %, stopped in lap 5, then (push_cm > 0) pushed on by hand at 20 cm/s with the
// motor at 0, stood again, and driven on by the motor for the rest.
struct HandPush {
  bool sure_before = false, sure_pushed = false, flagged = false, sure_end = false;
  bool map_kept = false;  // layout version, laps, model unchanged from stop to restart
  int resure_cm = -1;     // driven after the restart until sure again
  double end_err = 1e9;   // map position against the truth at the end
  int routes = 0, trails = 0;
};
static HandPush run_hand_push(const TrackPath& lap, double push_cm, double knock_s = 0) {
  double L = 0;
  for (const auto& g : lap.segs) L += std::ceil(g.len_cm / 0.1 - 1e-9) * 0.1;  // as CarSim lays it
  // a run-up on a straight: the radius measurement zeroes itself there
  TrackPath t;
  t.straight(8);
  const double L0 = std::ceil(8 * 12.8 / 0.1 - 1e-9) * 0.1;
  for (int i = 0; i < 12; i++) t.then(lap);
  Pipeline p;
  sim_pipeline(p);
  GraphLocator::Params gp;
  gp.straight_factor = 1.0f;
  p.gloc.set_params(gp);
  NewTrack::Params np;
  np.straight_factor = 1.0f;
  p.fresh.set_params(np);
  CarSim c;
  c.speed_cms = 40;
  HandPush out;
  const double stop_at = L0 + 5 * L + 130, dt = 1.0 / c.sim.rate_hz, s_ref = L0 + 4 * L + 250;
  double now = 0, t0 = 0, s0 = 0, s_go = 0;
  int phase = 0, pct = 40;  // 0 drive, 1 standing, 2 pushed, 3 standing, 4 drive
  uint32_t ver = 0, laps = 0;
  int n = 0;
  bool ref = false;
  float rx = 0, ry = 0, rh = 0;
  c.ride(p, t, 3.0f, [&](const Pipeline& q) {
    Pipeline& w = const_cast<Pipeline&>(q);
    now += dt;
    if (!ref && c.s_now >= s_ref) ref = q.gloc.best(&rx, &ry, &rh);
    if (phase == 0 && c.s_now >= stop_at) phase = 1, pct = 0, t0 = now;
    if (phase == 1 && now - t0 > 6) {
      phase = 2, t0 = now, s0 = c.s_now;
      out.sure_before = q.gloc.sure();
      ver = q.layout_version(), laps = q.lapfind.laps(), n = q.speed.samples();
    }
    if (phase == 2 && (push_cm > 0 ? c.s_now - s0 >= push_cm : now - t0 > knock_s)) phase = 3, t0 = now;
    if (phase == 3 && now - t0 > 4) {
      phase = 4, pct = 40, s_go = c.s_now;
      out.flagged = q.moved_by_hand();
      out.sure_pushed = q.gloc.sure();
      out.map_kept = ver == q.layout_version() && laps == q.lapfind.laps() && n == q.speed.samples();
    }
    if (phase == 4 && out.resure_cm < 0 && q.gloc.sure()) out.resure_cm = int(c.s_now - s_go);
    w.set_drive(true, pct);
    if (phase == 2) c.speed_cms = push_cm > 0 ? 20 : 1;
    else if (phase == 3) c.speed_cms = 0;
    else c.speed_cms += (pct - c.speed_cms) * std::min(1.0, dt / 0.6);
    if (phase == 4 && q.gloc.sure()) {  // against the reference, whole laps on
      float a = 0, b = 0;
      const double ahead = L - std::fmod(c.s_now - s_ref, L);  // to the reference
      double e = 1e9;
      if (q.gloc.distance_to(rx, ry, +1, 2000, &a)) e = std::fabs(std::remainder(a - ahead, L));
      if (q.gloc.distance_to(rx, ry, -1, 2000, &b)) e = std::min(e, std::fabs(std::remainder(-b - ahead, L)));
      out.end_err = e;
    }
  });
  TEST_ASSERT_TRUE(ref);
  TEST_ASSERT_EQUAL_INT(4, phase);
  out.sure_end = p.gloc.sure();
  out.routes = int(p.layout.routes().size());
  out.trails = int(p.fresh.trails().size());
  return out;
}

void test_moved_by_hand_keeps_map() {
  const TrackPath odd = layout_18_19(false, 1);
  const TrackPath oval = TrackPath().straight(4).r40(8).straight(4).r40(8);
  for (const TrackPath* lap : {&odd, &oval})
    for (double push : {60.0, 250.0}) {
      const HandPush r = run_hand_push(*lap, push);
      printf("moved by hand %3.0f cm (%s): flagged %d, sure before %d / pushed %d / end %d, map kept %d, "
             "sure again after %d cm, off by %.1f cm at the end, %d route(s), %d trail(s)\n",
             push, lap == &odd ? "odd" : "oval", r.flagged, r.sure_before, r.sure_pushed, r.sure_end,
             r.map_kept, r.resure_cm, r.end_err, r.routes, r.trails);
      // (a plain oval looks the same from both halves: only its best place counts)
      if (lap == &odd) TEST_ASSERT_TRUE(r.sure_before);
      TEST_ASSERT_TRUE(r.flagged);
      TEST_ASSERT_FALSE(r.sure_pushed);
      TEST_ASSERT_TRUE(r.map_kept);
      TEST_ASSERT_TRUE(r.sure_end);
      TEST_ASSERT_TRUE(r.end_err < 10);
      TEST_ASSERT_EQUAL_INT(1, r.routes);
      TEST_ASSERT_EQUAL_INT(0, r.trails);
    }
  // only knocked: still sure where it is
  const HandPush k = run_hand_push(odd, 0, 0.3);
  TEST_ASSERT_FALSE(k.flagged);
  TEST_ASSERT_TRUE(k.sure_pushed);
  TEST_ASSERT_TRUE(k.sure_end && k.end_err < 10);
}

void test_drive_speed_locates_stop() {
  float v40 = 0;
  const float with = drive_speed_error(true, &v40);
  const float without = drive_speed_error(false, nullptr);
  printf("drive speed: error at the stop %.1f cm with the setting, %.1f without; model 40%% = %.1f cm/s\n",
         with, without, v40);
  TEST_ASSERT_FLOAT_WITHIN(3.0f, 40.0f, v40);  // learned from the curves at 40 %
  TEST_ASSERT_TRUE(with < 10.0f);
  TEST_ASSERT_TRUE(without > with);
}

// ---------------- fleet ----------------

struct FleetRun {
  const char* file;
  int train;
  int64_t shift_us;  // added to its sample times (B starts later than A)
};

struct FleetProbe {
  uint32_t t_s = 0;
  int routes = 0, placed = 0;
  bool sure[2] = {false, false};
  uint32_t sure_samples[2] = {0, 0}, samples[2] = {0, 0};
};

// Feeds the runs interleaved by sample time, each to its train, as the CoreS3 would.
static void fleet_replay(Fleet& f, const std::vector<FleetRun>& runs,
                         const std::function<void(const Fleet&, int)>& each = nullptr) {
  struct Src {
    CsvRun run;
    size_t i = 0, di = 0;
    int train;
    int64_t shift;
  };
  std::vector<Src> src(runs.size());
  for (size_t k = 0; k < runs.size(); k++) {
    std::string path = __FILE__;
    path = path.substr(0, path.find_last_of('/')) + "/../data/" + runs[k].file;
    TEST_ASSERT_TRUE_MESSAGE(read_csv_file(path.c_str(), &src[k].run), path.c_str());
    TEST_ASSERT_TRUE(calibrate_for_replay(f.train(runs[k].train), src[k].run));
    src[k].train = runs[k].train;
    src[k].shift = runs[k].shift_us;
  }
  for (;;) {
    int next = -1;
    int64_t best = 0;
    for (size_t k = 0; k < src.size(); k++) {
      if (src[k].i >= src[k].run.samples.size()) continue;
      const int64_t t = src[k].run.samples[src[k].i].t_us + src[k].shift;
      if (next < 0 || t < best) {
        next = int(k);
        best = t;
      }
    }
    if (next < 0) break;
    Src& s = src[next];
    Sample x = s.run.samples[s.i++];
    apply_drive(f.train(s.train), s.run, &s.di, x.t_us);
    x.t_us += s.shift;
    f.feed(s.train, x);
    if (each) each(f, s.train);
  }
}

struct FleetOutcome {
  int routes = 0, placed = 0;
  uint32_t laps[2] = {0, 0}, segs[2] = {0, 0};
  uint32_t samples[2] = {0, 0}, sure[2] = {0, 0}, late_samples[2] = {0, 0}, late_sure[2] = {0, 0};
  double first_sure_s[2] = {0, 0};
};

// late_*: the samples from 3 s after the layout had min_placed placed routes.
static FleetOutcome run_fleet(Fleet& f, const std::vector<FleetRun>& runs, int min_placed) {
  FleetOutcome o;
  double placed_at = 0;
  f.train(0).set_drive(false, 0);
  fleet_replay(f, runs, [&](const Fleet& q, int i) {
    const Pipeline& p = q.train(i);
    ++o.samples[i];
    const double t = p.last_t_us() / 1e6 - 1.5;
    if (p.gloc.sure() && o.first_sure_s[i] == 0) o.first_sure_s[i] = t;
    o.sure[i] += p.gloc.sure();
    if (!placed_at && q.layout().placed_count() >= min_placed) placed_at = t;
    if (placed_at && t > placed_at + 3) {
      ++o.late_samples[i];
      o.late_sure[i] += p.gloc.sure();
    }
  });
  o.routes = int(f.layout().routes().size());
  o.placed = f.layout().placed_count();
  for (int i = 0; i < 2; i++) {
    o.laps[i] = f.train(i).lapfind.laps();
    o.segs[i] = f.train(i).segment_count();
  }
  return o;
}

// What a train alone does with a run: laps, segments, when it first knows where it is.
struct Alone {
  uint32_t laps = 0, segs = 0;
  double first_sure_s = 0;
};
static Alone run_alone(const char* name) {
  Pipeline p;
  std::vector<Segment> v;
  Alone a;
  replay_into(p, name, &v, [&](const Pipeline& q) {
    if (q.gloc.sure() && a.first_sure_s == 0) a.first_sure_s = q.last_t_us() / 1e6 - 1.5;
  });
  a.laps = p.lapfind.laps();
  a.segs = p.segment_count();
  return a;
}

// Train A learns the figure 8 (run 22); train B drives run 33 (the upper loop with its
// switches) 30 s later, on the layout A has by then: the layout is learned once, B knows where
// it is at once, and neither train's own results change.
void test_fleet_shared_layout_run_022_033() {
  const Alone a = run_alone("run_022.csv"), b = run_alone("run_033.csv");
  Fleet f;
  const auto o = run_fleet(f, {{"run_022.csv", 0, 0}, {"run_033.csv", 1, 30000000}}, 3);
  const double b_sure = o.first_sure_s[1] - 30;  // B's own start
  printf("fleet 22+33: routes %d, B sure %.1f s after its start (alone %.1f s), late sure %u/%u %u/%u\n",
         o.routes, b_sure, b.first_sure_s, o.late_sure[0], o.late_samples[0], o.late_sure[1],
         o.late_samples[1]);
  TEST_ASSERT_EQUAL_INT(3, o.routes);  // run 22's routes; B's lap was one of them
  TEST_ASSERT_EQUAL_INT(3, o.placed);
  TEST_ASSERT_EQUAL_UINT32(a.laps, o.laps[0]);
  TEST_ASSERT_EQUAL_UINT32(a.segs, o.segs[0]);
  TEST_ASSERT_EQUAL_UINT32(b.laps, o.laps[1]);
  TEST_ASSERT_EQUAL_UINT32(b.segs, o.segs[1]);
  TEST_ASSERT_TRUE(b_sure < 10.0);
  TEST_ASSERT_TRUE(b_sure < b.first_sure_s - 5.0);
  TEST_ASSERT_GREATER_THAN(o.late_samples[0] / 2, o.late_sure[0]);
  TEST_ASSERT_GREATER_THAN(o.late_samples[1] / 2, o.late_sure[1]);
}

// A drives only the upper loop (run 33), B the lower one (run 27): the loops join in the shared
// layout and A's locator gets the lower loop's track too.
void test_fleet_layout_joined_by_two_trains() {
  Fleet f;
  const auto o = run_fleet(f, {{"run_033.csv", 0, 0}, {"run_027.csv", 1, 0}}, 2);
  printf("fleet 33+27: routes %d placed %d, A graph switches %d\n", o.routes, o.placed,
         int(f.layout().graph().switches().size()));
  TEST_ASSERT_EQUAL_INT(2, o.routes);
  TEST_ASSERT_EQUAL_INT(2, o.placed);
  check_figure8_graph(f.layout().graph());
  // both trains' hypotheses run on the joined graph: the lower loop (A never drove it) is there
  TEST_ASSERT_TRUE(f.train(0).gloc.valid());
  TEST_ASSERT_TRUE(f.train(1).gloc.valid());
  printf("late %u/%u %u/%u\n", o.late_sure[0], o.late_samples[0], o.late_sure[1], o.late_samples[1]);
  TEST_ASSERT_GREATER_THAN(o.late_samples[0] / 2, o.late_sure[0]);
  TEST_ASSERT_GREATER_THAN(o.late_samples[1] / 2, o.late_sure[1]);
}

void test_fleet_save_load_reset() {
  Fleet f;
  run_fleet(f, {{"run_022.csv", 0, 0}, {"run_033.csv", 1, 30000000}}, 3);
  const std::string text = f.save_layout();
  TEST_ASSERT_EQUAL_INT(1, count_of(text, "gyro2 "));
  // train 0's part is the plain Pipeline text: without the gyro2 line they are identical
  std::string plain = text;
  const size_t g2 = plain.find("gyro2 ");
  plain.erase(g2, plain.find('\n', g2) + 1 - g2);
  TEST_ASSERT_EQUAL_STRING(f.train(0).save_layout().c_str(), plain.c_str());
  // a Pipeline reads a fleet's text, and a Fleet an old one
  Pipeline lone;
  TEST_ASSERT_TRUE(lone.load_layout(text));
  TEST_ASSERT_EQUAL_INT(3, lone.layout.placed_count());
  Fleet g;
  TEST_ASSERT_TRUE(g.load_layout(plain));
  TEST_ASSERT_EQUAL_FLOAT(1.0f, g.train(1).yaw.scale());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, f.train(0).yaw.scale(), g.train(0).yaw.scale());
  Fleet h;
  TEST_ASSERT_TRUE(h.load_layout(text));
  TEST_ASSERT_EQUAL_INT(3, h.layout().placed_count());
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, f.train(1).yaw.scale(), h.train(1).yaw.scale());
  TEST_ASSERT_TRUE(h.train(1).layout_loaded());
  TEST_ASSERT_EQUAL_STRING(text.c_str(), h.save_layout().c_str());
  // one train restarting keeps the layout; a fleet reset clears it
  h.reset_train(1);
  TEST_ASSERT_EQUAL_INT(3, h.layout().placed_count());
  h.reset();
  TEST_ASSERT_EQUAL_INT(0, int(h.layout().routes().size()));
  TEST_ASSERT_EQUAL_INT(0, h.layout().placed_count());
}

// A recording with train B's samples in it: "#b," lines next to train A's rows, B's calibration
// as "#calb". A Fleet replays both; a plain Pipeline reads it as train A alone, as before.
static std::string data_path_of(const char* name) {
  std::string path = __FILE__;
  return path.substr(0, path.find_last_of('/')) + "/../data/" + name;
}

void test_replay_csv_with_train_b() {
  const char* out = "/tmp/esplego_fleet_b_test.csv";
  {
    FILE* o = fopen(out, "w");
    TEST_ASSERT_NOT_NULL(o);
    FILE* a = fopen(data_path_of("run_022.csv").c_str(), "r");
    FILE* b = fopen(data_path_of("run_033.csv").c_str(), "r");
    TEST_ASSERT_TRUE(a && b);
    char line[256];
    while (fgets(line, sizeof line, a)) fputs(line, o);
    while (fgets(line, sizeof line, b)) {
      long long t;
      if (strncmp(line, "#cal,", 5) == 0) {
        fprintf(o, "#calb,%s", line + 5);
      } else if (sscanf(line, "%lld,", &t) == 1) {
        fprintf(o, "#b,%lld%s", t + 30000000LL, strchr(line, ','));  // 30 s later
      }
    }
    fclose(a);
    fclose(b);
    fclose(o);
  }
  // as a Fleet: the same outcome as feeding the two runs interleaved
  Fleet f;
  TEST_ASSERT_TRUE(replay_csv_fleet_file(f, out, nullptr));
  Fleet g;
  const auto o = run_fleet(g, {{"run_022.csv", 0, 0}, {"run_033.csv", 1, 30000000}}, 3);
  TEST_ASSERT_EQUAL_UINT32(o.laps[0], f.train(0).lapfind.laps());
  TEST_ASSERT_EQUAL_UINT32(o.laps[1], f.train(1).lapfind.laps());
  TEST_ASSERT_EQUAL_UINT32(o.segs[1], f.train(1).segment_count());
  TEST_ASSERT_EQUAL_INT(o.routes, int(f.layout().routes().size()));
  TEST_ASSERT_EQUAL_STRING(g.save_layout().c_str(), f.save_layout().c_str());
  // an old reader sees train A alone
  Pipeline p;
  TEST_ASSERT_TRUE(replay_csv_file(p, out));
  const Alone a = run_alone("run_022.csv");
  TEST_ASSERT_EQUAL_UINT32(a.laps, p.lapfind.laps());
  TEST_ASSERT_EQUAL_UINT32(a.segs, p.segment_count());
  remove(out);
}

void test_feed_stats() {
  FeedStats s;
  s.add(100);
  s.add(300);
  s.add(200);
  s.roll();
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 200.0f, s.mean());
  TEST_ASSERT_EQUAL_UINT32(300, s.max());
  TEST_ASSERT_EQUAL_UINT32(3, s.calls());
  s.add(50);
  s.roll();  // the window starts over, the peak does not
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 50.0f, s.mean());
  TEST_ASSERT_EQUAL_UINT32(50, s.max());
  TEST_ASSERT_EQUAL_UINT32(300, s.peak());
  s.roll();
  TEST_ASSERT_EQUAL_UINT32(0, s.calls());
  TEST_ASSERT_EQUAL_FLOAT(0, s.mean());
}

// ---------------- loops and crossing zones ----------------

// The loop of `g` through this exit of its switches: 2 the upper loop of the
// figure 8, 1 the lower one; `first` is the switch it enters the zone by.
static const LoopPath* loop_by_exit(const std::vector<LoopPath>& ls, int port, int in_sw) {
  for (const auto& l : ls) {
    bool hit = false;
    for (const auto& s : l.steps)
      if (s.sw == in_sw && s.in == in_sw * 3 + port) hit = true;
    if (hit) return &l;
  }
  return nullptr;
}

void test_loops_and_zone_of_figure8() {
  Pipeline p;
  std::vector<Segment> v;
  replay_into(p, "run_022.csv", &v);
  const auto ls = p.gloc.loops();
  TEST_ASSERT_EQUAL_INT(4, int(ls.size()));  // two loops, two directions
  const LoopPath *up = loop_by_exit(ls, 2, 0), *low = loop_by_exit(ls, 1, 1);
  TEST_ASSERT_TRUE(up && low);
  for (const LoopPath* l : {up, low}) {
    TEST_ASSERT_EQUAL_INT(4, int(l->steps.size()));  // run, switch, joint, switch
    for (const auto& s : l->steps)
      TEST_ASSERT_TRUE(s.in >= 0 && s.out >= 0);
  }
  const coord::ZoneMap z = coord::find_zones({*up, *low}, 50);
  TEST_ASSERT_EQUAL_INT(-1, z.no_room);
  TEST_ASSERT_EQUAL_INT(1, z.zones);
  for (int i = 0; i < 2; i++) {
    TEST_ASSERT_EQUAL_INT(1, int(z.pass[i].size()));
    const auto& q = z.pass[i][0];
    printf("zone on loop %d (%.0f cm): %.0f..%.0f, in sw%d port %d, out sw%d port %d\n", i,
           i ? low->len : up->len, q.in, q.out, q.in_node / 3, q.in_node % 3, q.out_node / 3,
           q.out_node % 3);
    TEST_ASSERT_FLOAT_WITHIN(8.0f, 54.0f, q.out - q.in);  // two switches, no more
    TEST_ASSERT_EQUAL_INT(i ? 1 : 2, q.in_node % 3);      // in and out by the exits
    TEST_ASSERT_EQUAL_INT(i ? 1 : 2, q.out_node % 3);
    TEST_ASSERT_EQUAL_INT(i, q.in_node / 3);  // entered from opposite ends
  }
  // the same loop twice shares everything: they cannot run together
  TEST_ASSERT_TRUE(coord::find_zones({*up, *up}, 50).no_room >= 0);
}

// The figure 8 from a drawing of its two loops (as from a photo): a frozen layout with both
// switches, the same crossing as the learned one, and the gyro scale left as it was.
void test_photo_layout_figure8() {
  std::vector<FitPt> marks;
  const auto up = drawing(fig8_upper(), 0.96f, 0.01f, 0.3f, 11, {0.5f}, &marks);
  const auto lo = drawing(fig8_lower(), 0.96f, 0.01f, 0.3f, 12);
  const auto fits = fit_loops({up, lo}, marks);
  const PhotoLayout pl = photo_layout(fits);
  printf("photo layout: ok %d, %d routes, %d switches %s\n", pl.ok, pl.routes, pl.switches,
         pl.why.c_str());
  TEST_ASSERT_TRUE(pl.ok);
  TEST_ASSERT_EQUAL_INT(2, pl.routes);
  TEST_ASSERT_EQUAL_INT(2, pl.switches);
  Pipeline p;
  p.yaw.set_scale(0.985f);
  TEST_ASSERT_TRUE(p.load_layout(pl.text));
  TEST_ASSERT_TRUE(p.frozen());
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.985f, p.yaw.scale());
  // marked as from a photo (MAP says so), also once saved and loaded again
  TEST_ASSERT_TRUE(p.from_photo());
  {
    Pipeline q;
    TEST_ASSERT_TRUE(q.load_layout(p.save_layout()));
    TEST_ASSERT_TRUE(q.from_photo());
    q.set_frozen(false);
    TEST_ASSERT_FALSE(q.from_photo());
  }
  const auto ls = p.gloc.loops();
  TEST_ASSERT_EQUAL_INT(4, int(ls.size()));
  const LoopPath *a = loop_by_exit(ls, 2, 0), *b = loop_by_exit(ls, 1, 1);
  if (!a || !b) {  // which switch is "0" depends on the drawing: the other way round
    a = loop_by_exit(ls, 2, 1);
    b = loop_by_exit(ls, 1, 0);
  }
  TEST_ASSERT_TRUE(a && b);
  const coord::ZoneMap z = coord::find_zones({*a, *b}, 50);
  TEST_ASSERT_EQUAL_INT(-1, z.no_room);
  TEST_ASSERT_EQUAL_INT(1, z.zones);
  for (int i = 0; i < 2; i++)
    TEST_ASSERT_FLOAT_WITHIN(8.0f, 54.0f, z.pass[i][0].out - z.pass[i][0].in);
}

// A train kept to one loop of the figure 8: always found there; and when a
// switch sends it onto the other loop, noticed.
static void run_on_loop(bool upper, bool wrong, double* sure, double* off_cm) {
  const TrackPath U = fig8_upper(), D = fig8_lower();
  auto len = [](const TrackPath& t) {
    double L = 0;
    for (const auto& g : t.segs) L += std::ceil(g.len_cm / 0.1 - 1e-9) * 0.1;
    return L;
  };
  const TrackPath &own = upper ? U : D, &other = upper ? D : U;
  TrackPath t;
  for (int i = 0; i < 4; i++) t.then(U).then(D);
  const double learned = 4 * (len(U) + len(D));
  for (int i = 0; i < 6; i++) t.then(own);
  const double left = learned + 6 * len(own);
  if (wrong) t.then(other);
  t.straight(3);
  Pipeline p;
  sim_pipeline(p);
  GraphLocator::Params gp;
  gp.straight_factor = 1.0f;
  p.gloc.set_params(gp);
  CarSim c;
  long n = 0, ok = 0;
  *off_cm = -1;
  bool early = false;
  c.ride(p, t, 3.0f, [&](const Pipeline& q) {
    Pipeline& w = const_cast<Pipeline&>(q);
    if (c.s_now < learned + 200) return;
    if (!q.gloc.on_loop()) {
      w.set_frozen(true);
      int seg, dir;
      if (!q.gloc.best_seg(&seg, &dir)) return;
      for (const auto& l : q.gloc.loops())
        if (l.find(seg, dir) >= 0) w.gloc.set_loop(&l);
      return;
    }
    if (c.s_now < left) {
      ++n;
      ok += q.gloc.sure();
      early = early || q.gloc.off_loop();
    } else if (q.gloc.off_loop() && *off_cm < 0) {
      *off_cm = c.s_now - left;
    }
  });
  TEST_ASSERT_TRUE(n > 0);
  TEST_ASSERT_FALSE(early);
  *sure = double(ok) / n;
}

void test_locator_keeps_to_loop() {
  for (bool upper : {true, false}) {
    double sure, off, sure2, off2;
    run_on_loop(upper, true, &sure, &off);
    run_on_loop(upper, false, &sure2, &off2);
    printf("kept to the %s loop: sure %.1f %%, wrong branch noticed %.0f cm behind the zone's start\n",
           upper ? "upper" : "lower", 100 * sure, off);
    TEST_ASSERT_TRUE(sure > 0.99 && sure2 > 0.99);
    TEST_ASSERT_TRUE(off > 0 && off < 170);
    TEST_ASSERT_TRUE(off2 < 0);
  }
}

// The same on real runs: run 33 drives the upper loop only (saved layout of
// run 22, kept to that loop); run 22 itself leaves the upper loop.
void test_recorded_runs_on_loop() {
  std::string learned;
  {
    Pipeline p;
    std::vector<Segment> v;
    replay_into(p, "run_022.csv", &v);
    learned = p.save_layout();
  }
  // the same track from a drawing of it (as from a photo), with the gyro scale the device
  // learned (a pushed photo layout keeps it)
  std::string photo;
  {
    std::vector<FitPt> marks;
    const auto up = drawing(fig8_upper(), 0.97f, 0.0f, 0.3f, 21, {0.5f}, &marks);
    const auto lo = drawing(fig8_lower(), 0.97f, 0.0f, 0.3f, 22);
    const PhotoLayout pl = photo_layout(fit_loops({up, lo}, marks));
    TEST_ASSERT_TRUE(pl.ok);
    photo = learned.substr(0, learned.find('\n') + 1) + pl.text;
  }
  for (int which = 0; which < 2; which++)
  for (const char* run : {"run_033.csv", "run_022.csv"}) {
    const std::string& layout = which ? photo : learned;
    const char* from = which ? "photo" : "learned";
    Pipeline p;
    TEST_ASSERT_TRUE(p.load_layout(layout));
    p.set_frozen(true);
    {  // the speed model is known by then, as on the device
      Pipeline q;
      std::vector<Segment> u;
      replay_into(q, "run_033.csv", &u);
      p.speed.load(q.speed.save().c_str());
    }
    long n = 0, ok = 0;
    double off_s = -1, set_s = -1, since = -1;  // sure in a row since
    std::vector<Segment> v;
    replay_into(p, run, &v, [&](const Pipeline& q) {
      Pipeline& w = const_cast<Pipeline&>(q);
      const double t = q.last_t_us() / 1e6 - 1.5;
      if (!q.gloc.on_loop()) {
        int seg, dir;
        if (!q.gloc.sure() || q.yaw.stationary()) since = -1;
        else if (since < 0) since = t;
        if (since < 0 || t - since < 4) return;
        if (q.gloc.best_run() < 0 || !q.gloc.best_seg(&seg, &dir)) return;
        int hits = 0;
        LoopPath l;
        for (const auto& x : q.gloc.loops())
          if (x.find(seg, dir) >= 0) ++hits, l = x;
        if (hits == 1) w.gloc.set_loop(&l), set_s = t;
        return;
      }
      if (off_s < 0) ++n, ok += q.gloc.sure();
      if (q.gloc.off_loop() && off_s < 0) off_s = t;
    });
    printf("%s on the %s map: kept to its loop from %.1f s: sure %.1f %%, off the loop at %.1f s\n",
           run, from, set_s, n ? 100.0 * ok / n : 0.0, off_s);
    if (which) TEST_ASSERT_FALSE(p.from_photo());  // driven on: no longer "from photo"
    TEST_ASSERT_TRUE(n > 0);
    TEST_ASSERT_TRUE(ok > n * 9 / 10);
    if (run[5] == '3') TEST_ASSERT_TRUE(off_s < 0);
    else TEST_ASSERT_TRUE(off_s > 0);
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
  RUN_TEST(test_lapfinder_finds_lap_and_route_change);
  RUN_TEST(test_lapfinder_needs_whole_turn);
  RUN_TEST(test_gyro_scale_learned_from_laps);
  RUN_TEST(test_recorded_laps_found);
  RUN_TEST(test_map_of_simulated_oval);
  RUN_TEST(test_map_of_recorded_layouts);
  RUN_TEST(test_carsim_matches_recorded_switch);
  RUN_TEST(test_figure8_upper_loop);
  RUN_TEST(test_figure8_lower_loop);
  RUN_TEST(test_figure8_alternating);
  RUN_TEST(test_piece_fit_figure8);
  RUN_TEST(test_piece_fit_matches_learned_map);
  RUN_TEST(test_recorded_run_022_figure8);
  RUN_TEST(test_layout_combines_run_022);
  RUN_TEST(test_layout_combines_simulated_figure8);
  RUN_TEST(test_locate_on_known_routes);
  RUN_TEST(test_graph_of_run_022);
  RUN_TEST(test_graph_from_switching_lap_only);
  RUN_TEST(test_graph_single_routes);
  RUN_TEST(test_graph_locator_follows_any_switching);
  RUN_TEST(test_new_track_drawn_before_lap);
  RUN_TEST(test_layout_saved_and_reloaded);
  RUN_TEST(test_layout_knows_reversed_and_misread_routes);
  RUN_TEST(test_layout_mismatch_and_full);
  RUN_TEST(test_frozen_layout);
  RUN_TEST(test_station_distance_on_run_022);
  RUN_TEST(test_station_stop_learns_coasting);
  RUN_TEST(test_stops_before_switches);
  RUN_TEST(test_switch_distance_on_run_022);
  RUN_TEST(test_figure8_reversed_run_026);
  RUN_TEST(test_lower_loop_placed_by_trail_run_027);
  RUN_TEST(test_wrong_route_replaced_by_repeated_laps);
  RUN_TEST(test_speed_model_fit);
  RUN_TEST(test_speed_follows_battery);
  RUN_TEST(test_auto_stops_at_switch_simulated);
  RUN_TEST(test_drive_speed_locates_stop);
  RUN_TEST(test_moved_by_hand_keeps_map);
  RUN_TEST(test_replay_csv_edges);
  RUN_TEST(test_fleet_shared_layout_run_022_033);
  RUN_TEST(test_fleet_layout_joined_by_two_trains);
  RUN_TEST(test_fleet_save_load_reset);
  RUN_TEST(test_replay_csv_with_train_b);
  RUN_TEST(test_feed_stats);
  RUN_TEST(test_loops_and_zone_of_figure8);
  RUN_TEST(test_photo_layout_figure8);
  RUN_TEST(test_locator_keeps_to_loop);
  RUN_TEST(test_recorded_runs_on_loop);
  return UNITY_END();
}
