// Crossings (lib/coord): the rule alone with random trains on made-up
// layouts, and two simulated trains (real sensor simulation, Fleet, locator,
// stop program) on the figure 8, judged by the cars' true places.
#include <unity.h>

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

#include "../test_tracking/car_sim.h"
#include "crossing.h"
#include "fleet.h"
#include "run_trains.h"
#include "stop_program.h"

using namespace tracking;
using namespace coord;

void setUp() {}
void tearDown() {}

// ---------------- the rule alone ----------------

struct Line {
  int res;  // >= 0: a run, < 0: switch -1-res
  float len;
};
static LoopPath path_of(const std::vector<Line>& l) {
  LoopPath p;
  for (const auto& x : l) {
    LoopPath::Step s;
    s.seg = x.res >= 0 ? x.res : 100 - x.res;
    if (x.res >= 0) s.run = x.res;
    else s.sw = -1 - x.res;
    s.at = p.len;
    s.len = x.len;
    p.len += x.len;
    p.steps.push_back(s);
  }
  return p;
}

// Trains as points with a speed on their loops, obeying the rule with a
// braking distance; now and then one goes blind or is taken by its knob (and
// then just stands). Never two in a zone, everybody keeps getting through.
static void run_rule(const char* name, const std::vector<LoopPath>& loops, int zones, uint32_t seed,
                     bool trouble) {
  const int n = int(loops.size());
  Crossing x;
  const ZoneMap z = find_zones(loops, Crossing::room(TrainSize(), x.params()));
  TEST_ASSERT_EQUAL_INT(-1, z.no_room);
  TEST_ASSERT_EQUAL_INT(zones, z.zones);
  std::vector<float> len;
  for (const auto& l : loops) len.push_back(l.len);
  x.configure(len, z, std::vector<TrainSize>(n));
  auto rnd = [&] { return (seed = seed * 1664525u + 1013904223u) >> 8; };
  struct T {
    double pos = 0, v = 0, vmax = 40, idle = 0;
    int passes = 0, lost = 0, knob = 0, zone = -1;
  };
  std::vector<T> t(n);
  std::vector<TrainIn> in(n);
  for (int i = 0; i < n; i++) {  // start just clear of a zone
    t[i].pos = z.pass[i][0].out + 26 + 3 * i;
    t[i].vmax = 25 + rnd() % 30;
  }
  const double dt = 0.02;
  double worst = 0;
  auto body_in = [&](int i, const ZonePass& q) {
    const double len_i = loops[i].len, from = q.in - 15, to = q.out + 15;
    double d = std::fmod(t[i].pos - from, len_i);
    if (d < 0) d += len_i;
    return d < to - from;
  };
  for (int k = 0; k < 60000; k++) {
    int troubled = -1;
    for (int i = 0; i < n; i++)
      if (t[i].lost > 0 || t[i].knob > 0) troubled = i;
    if (trouble && troubled < 0 && rnd() % 600 == 0) {  // one at a time
      const int i = rnd() % n;
      (rnd() % 2 ? t[i].lost : t[i].knob) = 100 + rnd() % 300;
    }
    for (int i = 0; i < n; i++) {
      in[i].sure = t[i].lost == 0;
      in[i].pos = float(std::fmod(t[i].pos, loops[i].len));
      in[i].controlled = t[i].knob == 0;
      in[i].stop_cm = 70;
    }
    const auto& o = x.update(float(dt), in);
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, int(x.fault()), name);
    for (int i = 0; i < n; i++) {
      double want = t[i].vmax;
      if (o[i].gate) want = std::min(want, std::max(0.0, double(o[i].gate_d)) * 1.5);
      if (o[i].halt || t[i].knob > 0) want = 0;  // the knob: stands wherever it is
      if (o[i].gate && o[i].gate_d < 1) want = 0;
      t[i].v += std::max(-200 * dt, std::min(60 * dt, want - t[i].v));
      t[i].pos += std::max(0.0, t[i].v) * dt;
      if (t[i].lost > 0 && !o[i].halt) --t[i].lost;  // found again only while driving
      if (t[i].knob > 0) --t[i].knob;
      int zone = -1;
      for (const auto& q : z.pass[i])
        if (body_in(i, q)) zone = q.zone;
      if (zone != t[i].zone && zone >= 0) ++t[i].passes;
      t[i].zone = zone;
      t[i].idle = t[i].v > 1 ? 0 : t[i].idle + dt;
      worst = std::max(worst, t[i].idle);
      for (int j = 0; j < i; j++)
        TEST_ASSERT_FALSE_MESSAGE(zone >= 0 && t[j].zone == zone, name);
    }
  }
  printf("%s, %d zone(s)%s: passages", name, z.zones, trouble ? ", with trouble" : "");
  for (const auto& q : t) {
    printf(" %d", q.passes);
    TEST_ASSERT_GREATER_THAN(trouble ? 15 : 25, q.passes);
  }
  printf(", longest wait %.0f s\n", worst);
  TEST_ASSERT_TRUE(worst < 70);
}

void test_rule_many_trains() {
  // three loops through one pair of switches
  const std::vector<LoopPath> star = {path_of({{0, 300}, {-1, 26}, {-2, 26}}),
                                      path_of({{1, 250}, {-1, 26}, {-2, 26}}),
                                      path_of({{2, 400}, {-2, 26}, {-1, 26}})};
  // a chain: the middle loop meets one neighbour at each end
  const std::vector<LoopPath> chain = {
      path_of({{0, 300}, {-1, 26}, {-2, 26}}),
      path_of({{1, 150}, {-1, 26}, {-2, 26}, {2, 150}, {-3, 26}, {-4, 26}}),
      path_of({{3, 300}, {-3, 26}, {-4, 26}})};
  // the same with no room for a train between the middle loop's zones on one side
  const std::vector<LoopPath> close = {
      path_of({{0, 300}, {-1, 26}, {-2, 26}}),
      path_of({{1, 250}, {-1, 26}, {-2, 26}, {2, 30}, {-3, 26}, {-4, 26}}),
      path_of({{3, 300}, {-3, 26}, {-4, 26}})};
  // four loops in a ring, each meeting the next (a circle of waits is possible)
  std::vector<LoopPath> ring;
  for (int i = 0; i < 4; i++) {
    const int a = -1 - i, b = -1 - (i + 1) % 4;
    ring.push_back(path_of({{2 * i, 120}, {a, 26}, {2 * i + 1, 120}, {b, 26}}));
  }
  for (uint32_t seed = 1; seed <= 6; seed++)
    for (bool trouble : {false, true}) {
      run_rule("star", star, 1, seed, trouble);
      run_rule("chain", chain, 2, seed, trouble);
      run_rule("close", close, 1, seed, trouble);
      run_rule("ring", ring, 4, seed, trouble);
    }
}

void test_rule_faults() {
  const std::vector<LoopPath> two = {path_of({{0, 300}, {-1, 26}, {-2, 26}}),
                                     path_of({{1, 250}, {-1, 26}, {-2, 26}})};
  const ZoneMap z = find_zones(two, 50);
  Crossing x;
  auto fresh = [&](std::vector<TrainIn>& in) {
    x.configure({two[0].len, two[1].len}, z, {TrainSize(), TrainSize()});
    in.assign(2, TrainIn());
    in[0].sure = in[1].sure = true;
    in[0].pos = in[1].pos = 100;
    x.update(0.1f, in);
    TEST_ASSERT_EQUAL_INT(0, int(x.fault()));
  };
  std::vector<TrainIn> in;
  fresh(in);
  in[0].sure = false;
  x.update(0.2f, in);  // a flicker
  TEST_ASSERT_FALSE(x.out()[0].halt);
  TEST_ASSERT_EQUAL_INT(-1, x.holder(0));
  x.update(0.2f, in);  // lost: takes the crossing, drives on to be found
  TEST_ASSERT_EQUAL_INT(0, x.holder(0));
  TEST_ASSERT_FALSE(x.out()[0].halt);
  TEST_ASSERT_TRUE(x.out()[1].gate);
  in[1].sure = false;  // both
  x.update(0.4f, in);
  TEST_ASSERT_EQUAL_INT(int(Fault::BOTH_LOST), int(x.fault()));
  TEST_ASSERT_TRUE(x.out()[0].halt && x.out()[1].halt);
  fresh(in);  // lost while the other one is crossing: stands until it is through
  in[1].pos = 270;
  x.update(0.1f, in);
  TEST_ASSERT_EQUAL_INT(1, x.holder(0));
  in[0].sure = false;
  x.update(0.4f, in);
  TEST_ASSERT_TRUE(x.out()[0].halt);
  TEST_ASSERT_FALSE(x.out()[1].halt || x.out()[1].gate);
  in[1].pos = 30;
  x.update(0.1f, in);
  TEST_ASSERT_EQUAL_INT(0, x.holder(0));
  TEST_ASSERT_FALSE(x.out()[0].halt);
  fresh(in);  // in the crossing without holding it
  in[1].pos = 270;
  x.update(0.1f, in);
  in[0].pos = 320;
  x.update(0.1f, in);
  TEST_ASSERT_EQUAL_INT(int(Fault::IN_ZONE), int(x.fault()));
  fresh(in);
  in[0].off_loop = true;
  x.update(0.1f, in);
  TEST_ASSERT_EQUAL_INT(int(Fault::OFF_LOOP), int(x.fault()));
  fresh(in);  // granted, a flicker on the way: keeps it
  in[0].pos = 230;
  x.update(0.1f, in);
  TEST_ASSERT_EQUAL_INT(0, x.holder(0));
  in[1].pos = 200;
  in[0].sure = false;
  x.update(0.1f, in);
  in[0].sure = true;
  in[0].pos = 235;
  x.update(0.1f, in);
  TEST_ASSERT_EQUAL_INT(0, x.holder(0));
  TEST_ASSERT_FALSE(x.out()[0].gate);
}

// ---------------- two simulated trains ----------------

static TrackPath upper() {  // run 22's loops, as in test_tracking
  TrackPath t;
  t.switch_facing(1).r40(-1).straight(1).r40(4).straight(2).r40(4).straight(7).r56(8)
      .r40(-1).switch_trailing(1);
  return t;
}
static TrackPath lower() {
  TrackPath t;
  t.switch_straight().r40(-8).straight(4).r40(-8).switch_straight();
  return t;
}
static TrackPath reversed(const TrackPath& t) {
  TrackPath r;
  for (auto i = t.segs.rbegin(); i != t.segs.rend(); ++i) r.segs.push_back({i->len_cm, -i->curv});
  return r;
}
static double laid(const TrackPath& t) {
  double L = 0;
  for (const auto& g : t.segs)
    for (double d = 0; d < g.len_cm; d += 0.1) L += 0.1;
  return L;
}

struct Motor {  // true speed (cm/s) at a setting, 0.6 s lag
  double k, c;
  double v(double pct) const { return pct <= 0 ? 0.0 : std::max(0.0, k * pct - c); }
};

static void tune(Pipeline& p) {  // the simulated train keeps its speed on straights
  TrackMap::Params mp;
  mp.straight_speed_factor = 1.0f;
  p.map.set_params(mp);
  GraphLocator::Params gp;
  gp.straight_factor = 1.0f;
  p.gloc.set_params(gp);
  NewTrack::Params np;
  np.straight_factor = 1.0f;
  p.fresh.set_params(np);
}

// The map and a train's speed model, learned by driving both loops.
static std::string learn(const Motor& m, std::string* model) {
  TrackPath t;
  for (int i = 0; i < 4; i++) t.then(upper()).then(lower());
  t.straight(3);
  Pipeline p;
  tune(p);
  CarSim c;
  int pct = 30;
  c.speed_cms = m.v(pct);
  c.ride(p, t, 3.0f, [&](const Pipeline& q) {
    Pipeline& w = const_cast<Pipeline&>(q);
    pct = int(c.s_now / 400) % 2 ? 50 : 30;
    w.set_drive(true, pct);
    c.speed_cms += (m.v(pct) - c.speed_cms) / 200.0 / 0.6;
  });
  TEST_ASSERT_TRUE(p.speed.ready());
  TEST_ASSERT_EQUAL_INT(2, int(p.layout.graph().switches().size()));
  *model = p.speed.save();
  return p.save_layout();
}

struct Car {
  CarSim c;
  Motor m{1, 0};
  StopProgram prog;
  TrackPath own;
  double lap = 0, sw_in = 0, sw_out = 0, lead = 0;  // trailing / facing switch lengths; s of the first lap
  int cruise = 40, pct = 0;
  bool controlled = true, sensor = true, lost = false;  // lost: its samples do not arrive
  int knob = 0;         // the setting while the knob drives
  double push = 0;      // cm/s by hand
  // seen
  int crossings = 0;
  double wait_s = 0, worst_wait = 0, nose_gap = 1e9;
  bool in = false;
  int slow_free = 0;

  // signed place of the sensor against the crossing it is nearest to: laps
  // start (s = lead + k * lap) in the middle of it
  bool in_zone() const {
    const double u = std::fmod(c.s_now - lead + 100 * lap, lap);
    return u < sw_out + 15 || u > lap - sw_in - 15;
  }
  double to_zone() const {  // nose to the crossing's start
    const double u = std::fmod(c.s_now - lead + 100 * lap, lap);
    return lap - sw_in - 15 - u;
  }
};

struct World {
  Fleet f;
  Car car[2];
  RunTrains run;
  double t = 0;
  bool crash = false, single = false;  // single: car 1 is not there
  StopRules rules[2];

  World(bool b_reversed = true, double ka = 1.1, double kb = 1.0, int ca = 40, int cb = 40) {
    static std::string layout, model_a, model_b;
    static double was_a = 0, was_b = 0;
    if (was_a != ka || was_b != kb) {
      layout = learn({ka, 6}, &model_a);
      learn({kb, 4}, &model_b);
      was_a = ka, was_b = kb;
    }
    tune(f.train(0));
    tune(f.train(1));
    TEST_ASSERT_TRUE(f.load_layout(layout));
    f.set_frozen(true);
    f.train(1).restore_scale(f.train(0).yaw.scale(), 3);
    f.train(0).speed.load(model_a.c_str());
    f.train(1).speed.load(model_b.c_str());
    car[0].m = {ka, 6};
    car[1].m = {kb, 4};
    car[0].cruise = ca;
    car[1].cruise = cb;
    car[0].own = upper();
    car[1].own = b_reversed ? reversed(lower()) : lower();
    TrackPath div, str;
    div.switch_facing(1);
    str.switch_straight();
    car[0].sw_in = car[0].sw_out = laid(div);
    car[1].sw_in = car[1].sw_out = laid(str);
    place(0, car[0].own, car[0].sw_in + 25);
    place(1, car[1].own, car[1].sw_in + 25);
    car[1].c.sim.rng = 777;
    car[1].c.sim.bias_dps = -0.5f;
    for (auto& r : rules) r = StopRules();
  }
  // Puts car i `before` cm before the end of a lap (the middle of the crossing): the sensor.
  void place(int i, const TrackPath& lap, double before, int laps = 150) {
    TrackPath t;
    double left = before + 6;  // the car's path starts under its rear bogie
    for (auto s = lap.segs.rbegin(); s != lap.segs.rend() && left > 0; ++s) {
      const double l = std::min(left, s->len_cm);
      t.segs.insert(t.segs.begin(), {l, s->curv});
      left -= l;
    }
    car[i].lead = laid(t);
    car[i].lap = laid(lap);
    for (int k = 0; k < laps; k++) t.then(lap);
    car[i].c.lay(t);
    car[i].c.speed_cms = 0;
  }
  std::vector<RunIn> in() {
    std::vector<RunIn> v(single ? 1 : 2);
    for (int i = 0; i < int(v.size()); i++) {
      v[i].p = &f.train(i);
      v[i].controlled = car[i].controlled;
      v[i].sensor = car[i].sensor;
      v[i].stop_cm = car[i].prog.stop().needs_cm(f.train(i).speed_cms());
    }
    return v;
  }
  void park(double s) {
    for (double e = t + s; t < e; t += 0.005)
      for (int i = 0; i < 2; i++) {
        f.train(i).set_drive(true, 0);
        f.feed(i, car[i].c.sample());
        car[i].c.advance();
      }
  }
  // One sample time. The samples of a silent sensor are lost.
  void step() {
    const double dt = 0.005;
    const auto& cmd = run.update(float(dt), in());
    for (int i = 0; i < (single ? 1 : 2); i++) {
      Car& q = car[i];
      Pipeline& p = f.train(i);
      if (!q.controlled) {
        q.pct = q.knob;
        q.prog.reset();
      } else if (!cmd[i].drive) {
        q.pct = 0;
        q.prog.reset();
      } else {
        q.pct = q.prog.update(float(dt), p, rules[i], p.yaw.stationary(), cmd[i].slow ? std::min(30, q.cruise) : q.cruise, cmd[i].gate);
      }
      p.set_drive(true, q.pct);
      q.c.speed_cms += (q.m.v(q.pct) - q.c.speed_cms) * std::min(1.0, dt / 0.6);
      if (q.pct == 0 && q.c.speed_cms < 0.3) q.c.speed_cms = 0;
      if (q.push > 0) q.c.speed_cms = q.push;
      const Sample s = q.c.sample();
      if (q.sensor && !q.lost) f.feed(i, s);
      q.c.advance();
      const bool in = q.in_zone();
      if (in && !q.in) ++q.crossings;
      q.in = in;
      if (q.c.speed_cms < 1) {
        q.wait_s += dt;
        if (run.state() == RunTrains::State::RUN && run.crossing().out()[i].why == Why::WAITING)
          q.nose_gap = std::min(q.nose_gap, q.to_zone());
      } else {
        q.wait_s = 0;
      }
      q.worst_wait = std::max(q.worst_wait, q.wait_s);
    }
    if (car[0].in && car[1].in) crash = true;
    t += dt;
  }
  bool until(const std::function<bool()>& done, double max_s) {
    for (const double e = t + max_s; t < e;) {
      step();
      if (done()) return true;
    }
    return false;
  }
  bool both_known() {
    const auto busy = [&] { return run.state() != RunTrains::State::START; };
    return until(busy, 240) && run.go(in()) && until(busy, 240);
  }
  bool started() {
    park(3);
    if (!run.start(in(), {TrainSize(), TrainSize()})) return false;
    return both_known() && run.state() == RunTrains::State::RUN;
  }
  void say(const char* what) {
    printf("%s: t %.0f s, state %d problem %d train %d sw %d, crossings %d / %d, nose gap %.1f / %.1f, "
           "longest wait %.1f / %.1f s%s\n",
           what, t, int(run.state()), int(run.problem()), run.problem_train(), run.problem_switch(),
           car[0].crossings, car[1].crossings, car[0].nose_gap, car[1].nose_gap, car[0].worst_wait,
           car[1].worst_wait, crash ? ", CRASH" : "");
  }
};

void test_two_trains_run() {
  const int speeds[][2] = {{40, 40}, {30, 55}, {60, 35}, {50, 50}};
  for (const auto& s : speeds) {
    World w(true, 1.1, 1.0, s[0], s[1]);
    const bool ok = w.started();
    w.say("started");
    TEST_ASSERT_TRUE(ok);
    for (auto& c : w.car) c.crossings = 0, c.worst_wait = c.wait_s = 0;
    w.until([&] { return w.run.state() != RunTrains::State::RUN || w.crash ||
                         (w.car[0].crossings >= 30 && w.car[1].crossings >= 30); }, 1200);
    char b[40];
    snprintf(b, sizeof b, "speeds %d/%d", s[0], s[1]);
    w.say(b);
    TEST_ASSERT_FALSE(w.crash);
    TEST_ASSERT_EQUAL_INT(int(RunTrains::State::RUN), int(w.run.state()));
    for (const auto& c : w.car) {
      TEST_ASSERT_GREATER_OR_EQUAL(30, c.crossings);
      TEST_ASSERT_TRUE(c.nose_gap > 5);
      TEST_ASSERT_TRUE(c.worst_wait < 12);
    }
  }
}

// Runs on until both have crossed `n` more times (or the run ends).
static bool go_on(World& w, int n, double max_s = 200) {
  const int a = w.car[0].crossings + n, b = w.car[1].crossings + n;
  return w.until([&] { return w.run.state() != RunTrains::State::RUN || w.crash ||
                              (w.car[0].crossings >= a && w.car[1].crossings >= b); }, max_s) &&
         w.run.state() == RunTrains::State::RUN && !w.crash;
}
static void expect_fault(World& w, RunTrains::Problem p, const char* what) {
  w.say(what);
  TEST_ASSERT_FALSE_MESSAGE(w.crash, what);
  TEST_ASSERT_EQUAL_INT_MESSAGE(int(RunTrains::State::FAULT), int(w.run.state()), what);
  TEST_ASSERT_EQUAL_INT_MESSAGE(int(p), int(w.run.problem()), what);
}
// Runs on until train i is this far (nose, cm) from the crossing.
static void until_at(World& w, int i, double cm) {
  TEST_ASSERT_TRUE(w.until([&] { const double d = w.car[i].to_zone(); return d < cm && d > cm - 5; }, 60));
}

// A station on train A's loop; B keeps going meanwhile.
void test_station_stop_does_not_block() {
  World w;
  TEST_ASSERT_TRUE(w.started());
  until_at(w, 0, 200);
  float x, y, h;
  TEST_ASSERT_TRUE(w.f.train(0).gloc.best(&x, &y, &h));
  w.f.train(0).set_station(x, y);
  w.rules[0].station = true;
  w.rules[0].wait_station_s = 20;
  const int b = w.car[1].crossings, a = w.car[0].crossings, n = w.car[0].prog.stop().stops();
  TEST_ASSERT_TRUE(go_on(w, 5, 300));
  w.say("station");
  TEST_ASSERT_GREATER_OR_EQUAL(4, w.car[0].prog.stop().stops() - n);
  TEST_ASSERT_GREATER_THAN(2 * (w.car[0].crossings - a), w.car[1].crossings - b);
}

// B's data stop for 2 s (and once its node restarts as well): B halts, A does
// not enter meanwhile, B is found again and both go on. At several places.
void test_sensor_gap() {
  for (bool restart : {false, true})
    for (double at : {250.0, 150.0, 60.0, 10.0, -30.0}) {
      World w;
      TEST_ASSERT_TRUE(w.started());
      TEST_ASSERT_TRUE(go_on(w, 1));
      until_at(w, 1, at);
      const double gap = restart ? 6 : 2, t0 = w.t;
      // the samples stop; the CoreS3 notices after half a second
      w.car[1].lost = true;
      w.until([&] { return w.t > t0 + 0.5; }, 5);
      w.car[1].sensor = false;
      w.until([&] { return w.crash || w.t > t0 + gap; }, 10);
      if (restart) {  // bias and gravity come with its status
        const float bias[3] = {0, 0, w.car[1].c.sim.bias_dps}, up[3] = {0, 0, 1};
        w.f.reset_train(1);
        w.f.train(1).yaw.set_calibration(bias, up);
      }
      w.car[1].lost = false;
      w.car[1].sensor = true;
      const bool ok = go_on(w, 4);
      char b[64];
      snprintf(b, sizeof b, "B silent %.0f s at %.0f cm%s", gap, at, restart ? ", restarted" : "");
      w.say(b);
      TEST_ASSERT_TRUE(ok);
    }
}

// The knob takes B over in the middle of its loop, and in the crossing.
void test_knob_takeover() {
  for (double at : {150.0, -20.0}) {
    World w;
    TEST_ASSERT_TRUE(w.started());
    until_at(w, 1, at);
    w.car[1].controlled = false;
    w.car[1].knob = 0;
    const int a = w.car[0].crossings;
    w.until([&] { return w.crash; }, 30);  // B stands; A waits before the crossing
    TEST_ASSERT_FALSE(w.crash);
    TEST_ASSERT_LESS_OR_EQUAL(1, w.car[0].crossings - a);
    TEST_ASSERT_TRUE(w.car[0].c.speed_cms < 1);
    w.car[1].controlled = true;
    const bool ok = go_on(w, 4);
    w.say("knob took B over");
    TEST_ASSERT_TRUE(ok);
  }
  // it drives on into the crossing while A is in it: everything stops
  World w;
  TEST_ASSERT_TRUE(w.started());
  until_at(w, 0, 5);
  w.car[1].controlled = false;
  w.car[1].knob = 60;
  w.until([&] { return w.run.state() != RunTrains::State::RUN; }, 30);
  w.say("knob drives B on");
  TEST_ASSERT_TRUE(w.run.state() == RunTrains::State::FAULT || !w.crash);
}

// A stands at its gate and is pushed back by hand.
void test_pushed_by_hand() {
  World w(true, 1.1, 1.0, 40, 30);
  TEST_ASSERT_TRUE(w.started());
  until_at(w, 0, 200);
  w.run.pause(true);
  w.until([] { return false; }, 6);
  w.car[0].push = 15;
  w.until([] { return false; }, 4);
  w.car[0].push = 0;
  w.until([] { return false; }, 3);
  TEST_ASSERT_TRUE(w.f.train(0).moved_by_hand());
  w.run.pause(false);
  const bool ok = go_on(w, 4);
  w.say("A pushed by hand");
  TEST_ASSERT_TRUE(ok);
}

// Both trains the same way round: they need the same switch set differently.
void test_start_same_way_round() {
  World w(false);
  TEST_ASSERT_FALSE(w.started());
  expect_fault(w, RunTrains::Problem::SWITCH, "both the same way round");
  TEST_ASSERT_TRUE(w.run.problem_switch() >= 0);
}

// One real train, B only imagined: A waits for it and goes on.
void test_virtual_train() {
  World w;
  w.park(3);
  std::vector<RunIn> in(1, w.in()[0]);
  TEST_ASSERT_TRUE(w.run.start(in, {TrainSize(), TrainSize()}));
  w.single = true;
  TEST_ASSERT_TRUE(w.until([&] { return w.run.state() == RunTrains::State::RUN; }, 120));
  const int a = w.car[0].crossings;
  int waits = 0;
  bool was = false;
  w.until([&] {
    const bool now = w.run.crossing().out()[0].why == Why::WAITING && w.car[0].c.speed_cms < 1;
    waits += now && !was;
    was = now;
    return w.run.state() != RunTrains::State::RUN || w.car[0].crossings >= a + 15;
  }, 400);
  printf("virtual B: A crossed %d times, waited %d times, nose gap %.1f: %s\n", w.car[0].crossings - a,
         waits, w.car[0].nose_gap, w.run.text().c_str());
  TEST_ASSERT_EQUAL_INT(int(RunTrains::State::RUN), int(w.run.state()));
  TEST_ASSERT_GREATER_THAN(0, waits);
  TEST_ASSERT_TRUE(w.car[0].nose_gap > 5);
}

// Switch 1 set wrong: B leaves the lower loop for A's.
void test_start_wrong_switch() {
  World w;
  w.place(1, upper(), 0);  // B is really on the upper loop too, ...
  TrackPath t;             // ... coming from its place on the lower one
  const TrackPath own = reversed(lower());
  double left = laid(TrackPath().straight(2)) + 25 + 6;
  for (auto s = own.segs.rbegin(); left > 0; ++s) {
    const double l = std::min(left, s->len_cm);
    t.segs.insert(t.segs.begin(), {l, s->curv});
    left -= l;
  }
  for (int i = 0; i < 20; i++) t.then(reversed(upper()));
  w.car[1].c.lay(t);
  w.park(3);
  TEST_ASSERT_TRUE(w.run.start(w.in(), {TrainSize(), TrainSize()}));
  const double out_at = laid(TrackPath().straight(2)) * 2 + 25 + 6;  // B leaves the crossing
  w.both_known();
  w.until([&] { return w.car[1].c.speed_cms < 0.1; }, 5);
  printf("B led onto A's loop: B's nose stopped %.0f cm behind the crossing, A's stands %.0f cm from it\n",
         w.car[1].c.s_now + 15 - out_at, w.car[0].to_zone());
  TEST_ASSERT_EQUAL_INT(int(RunTrains::State::FAULT), int(w.run.state()));
  TEST_ASSERT_EQUAL_INT(int(RunTrains::Problem::SAME_LOOP), int(w.run.problem()));
  TEST_ASSERT_TRUE(w.car[1].c.s_now + 15 - out_at < w.car[0].to_zone() - 20);
}

// A switch moves while running: A is led onto the lower loop. Noticed, all stop.
void test_switch_moves_while_running() {
  World v;  // A's path with two right laps, then the lower loop
  TrackPath p;
  const TrackPath own = upper();
  double left = laid(TrackPath().switch_facing(1)) + 25 + 6;
  for (auto s = own.segs.rbegin(); left > 0; ++s) {
    const double l = std::min(left, s->len_cm);
    p.segs.insert(p.segs.begin(), {l, s->curv});
    left -= l;
  }
  for (int i = 0; i < 4; i++) p.then(own);
  const double wrong_at = laid(p);
  for (int i = 0; i < 4; i++) p.then(lower());
  v.car[0].c.lay(p);
  TEST_ASSERT_TRUE(v.started());
  v.until([&] { return v.run.state() != RunTrains::State::RUN; }, 200);
  printf("A on the wrong loop since %.0f cm\n", v.car[0].c.s_now - wrong_at);
  v.say("switch moved");
  TEST_ASSERT_EQUAL_INT(int(RunTrains::State::FAULT), int(v.run.state()));
  TEST_ASSERT_EQUAL_INT(int(RunTrains::Problem::OFF_LOOP), int(v.run.problem()));
  TEST_ASSERT_TRUE(v.car[0].c.s_now - wrong_at < 150);
}

void test_both_lost() {
  World w;
  TEST_ASSERT_TRUE(w.started());
  until_at(w, 0, 200);
  w.car[0].sensor = w.car[1].sensor = false;
  w.until([&] { return w.run.state() != RunTrains::State::RUN; }, 5);
  expect_fault(w, RunTrains::Problem::BOTH_LOST, "both silent");
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_rule_faults);
  RUN_TEST(test_rule_many_trains);
  RUN_TEST(test_two_trains_run);
  RUN_TEST(test_station_stop_does_not_block);
  RUN_TEST(test_sensor_gap);
  RUN_TEST(test_knob_takeover);
  RUN_TEST(test_pushed_by_hand);
  RUN_TEST(test_virtual_train);
  RUN_TEST(test_start_same_way_round);
  RUN_TEST(test_start_wrong_switch);
  RUN_TEST(test_switch_moves_while_running);
  RUN_TEST(test_both_lost);
  return UNITY_END();
}
