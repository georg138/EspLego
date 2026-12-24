// The track map from a photo: synthetic photos of the figure 8 (bands of track with
// sleepers on a wooden floor, tilted, uneven light, noise) give the same pieces as the track.
#include <unity.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>

#include "../test_tracking/car_sim.h"
#include "photo.h"
#include "photo_json.h"
#include "pipeline.h"
#include "replay_csv.h"

#include "photo_decode.h"

using tracking::FitPt;

void setUp() {}
void tearDown() {}

static TrackPath fig8_upper() {
  TrackPath t;
  return t.switch_facing(1).r40(-1).straight(1).r40(4).straight(2).r40(4).straight(7).r56(8).r40(-1)
      .switch_trailing(1);
}
static TrackPath fig8_lower() {
  TrackPath t;
  return t.switch_straight().r40(-8).straight(4).r40(-8).switch_straight();
}

struct Shot {
  float tilt_deg = 0, tilt_dir = 0;  // the camera tilted (deg) about an axis at tilt_dir (rad)
  float rot = 0;                 // the photo turned (rad)
  float zoom = 1.0f;             // 1: the layout fills ~85 % of the photo
  float noise = 8;               // per pixel, in 0..255
  float light = 0.3f;            // brighter towards one corner
  unsigned seed = 1;
};

// The figure 8 photographed. Both loops start at the junction (the switches' common points).
static float g_ppc = 0;
static photo::Image take(const Shot& s, int W = 1200, int H = 1000) {
  std::vector<FitPt> c = drawing(fig8_upper(), 1, 0, 0, 1);
  const auto lo = drawing(fig8_lower(), 1, 0, 0, 1);
  c.insert(c.end(), lo.begin(), lo.end());
  float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
  for (const FitPt& p : c) x0 = std::min(x0, p.x), y0 = std::min(y0, p.y), x1 = std::max(x1, p.x), y1 = std::max(y1, p.y);
  // track on a 0.25 cm grid: within 3.2 cm of the centre line; sleepers across it every 1.6 cm
  const float res = 0.25f, m = 10;
  const int gw = int((x1 - x0 + 2 * m) / res), gh = int((y1 - y0 + 2 * m) / res);
  std::vector<float> along(size_t(gw) * gh, -1);  // arc length of the nearest centre point
  std::vector<float> d2(size_t(gw) * gh, 1e9f);
  float sacc = 0;
  for (size_t i = 0; i < c.size(); i++) {
    const float sx = (c[i].x - x0 + m) / res, sy = (c[i].y - y0 + m) / res;
    const int r = int(3.2f / res) + 1;
    for (int yy = int(sy) - r; yy <= int(sy) + r; yy++)
      for (int xx = int(sx) - r; xx <= int(sx) + r; xx++) {
        if (xx < 0 || yy < 0 || xx >= gw || yy >= gh) continue;
        const float d = ((xx - sx) * (xx - sx) + (yy - sy) * (yy - sy)) * res * res;
        if (d < 3.2f * 3.2f && d < d2[size_t(yy) * gw + xx]) {
          d2[size_t(yy) * gw + xx] = d;
          along[size_t(yy) * gw + xx] = sacc;
        }
      }
    sacc += 1;
  }
  std::mt19937 rng(s.seed);
  std::normal_distribution<float> nd(0, s.noise);
  photo::Image img;
  img.w = W;
  img.h = H;
  img.rgba.resize(size_t(W) * H * 4);
  const float cx = W / 2.0f, cy = H / 2.0f, mx = (x0 + x1) / 2, my = (y0 + y1) / 2;
  const float cr = std::cos(s.rot), sr = std::sin(s.rot);
  const float ppc = s.zoom * 0.85f * std::min(W, H) / std::max(x1 - x0, y1 - y0);
  g_ppc = ppc;
  // the camera aimed at the layout: the photo's centre shows the layout's centre
  float a0 = 0, b0 = 0;
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++) {
      if (y == 0 && x == 0) {  // (the floor point at the centre, once)
        const float f = 0.8f * std::max(W, H);
        const float th = s.tilt_deg * 3.14159265f / 180, ax = std::cos(s.tilt_dir), ay = std::sin(s.tilt_dir);
        const float rx = ay * f * std::sin(th), ry = -ax * f * std::sin(th), rz = f * std::cos(th);
        a0 = rx / rz * f / ppc;
        b0 = ry / rz * f / ppc;
      }
      // a pinhole camera (focal 0.8 x the longer side) tilted against the floor below it
      const float u = x - cx, v = y - cy, f = 0.8f * std::max(W, H);
      const float th = s.tilt_deg * 3.14159265f / 180, ax = std::cos(s.tilt_dir), ay = std::sin(s.tilt_dir);
      const float ct = std::cos(th), st = std::sin(th);
      // Rodrigues: the ray (u, v, f) turned about (ax, ay, 0)
      const float dot = u * ax + v * ay;
      const float rx = u * ct + (ay * f) * st + ax * dot * (1 - ct);
      const float ry = v * ct + (-ax * f) * st + ay * dot * (1 - ct);
      const float rz = f * ct + (ax * v - ay * u) * st;
      const float a = rx / rz * f / ppc - a0, b = ry / rz * f / ppc - b0;
      const float X = cr * a - sr * b + mx, Y = -(sr * a + cr * b) + my;  // photo y runs down
      const int gx = int((X - x0 + m) / res), gy = int((Y - y0 + m) / res);
      float r, g, bl;
      const bool track = gx >= 0 && gy >= 0 && gx < gw && gy < gh && along[size_t(gy) * gw + gx] >= 0;
      if (track) {
        const bool sleeper = std::fmod(along[size_t(gy) * gw + gx], 1.6f) < 0.8f;
        const bool rail = std::fabs(std::sqrt(d2[size_t(gy) * gw + gx]) - 1.9f) < 0.25f;
        r = g = bl = rail ? 150 : sleeper ? 70 : 95;
      } else {  // wood: grain along x
        const float grain = 12 * std::sin(Y * 0.9f + 3 * std::sin(X * 0.05f));
        r = 175 + grain, g = 135 + grain * 0.8f, bl = 95 + grain * 0.5f;
      }
      const float lit = 1 - s.light * (float(x) / W + float(y) / H) / 2;
      const float px[3] = {r * lit + nd(rng), g * lit + nd(rng), bl * lit + nd(rng)};
      for (int k = 0; k < 3; k++)
        img.rgba[(size_t(y) * W + x) * 4 + k] = uint8_t(std::max(0.0f, std::min(255.0f, px[k])));
      img.rgba[(size_t(y) * W + x) * 4 + 3] = 255;
    }
  return img;
}

static bool same_lap(const std::string& a, const std::string& b) {
  if (a.size() != b.size()) return false;
  const std::string bb = b + " " + b;
  return (bb + " ").find(a + " ") != std::string::npos;
}

// The figure 8's laps in either direction, as the fitter writes them.
static void expected(std::string* up_f, std::string* up_r, std::string* lo_f, std::string* lo_r) {
  auto rev = [](const std::vector<FitPt>& v) { return std::vector<FitPt>(v.rbegin(), v.rend()); };
  std::vector<FitPt> marks;
  const auto up = drawing(fig8_upper(), 1, 0, 0, 1, {0.5f}, &marks);
  const auto lo = drawing(fig8_lower(), 1, 0, 0, 1);
  const auto f = tracking::fit_loops({up, lo}, marks);
  const auto r = tracking::fit_loops({rev(up), rev(lo)}, marks);
  *up_f = tracking::describe(f[0].map);
  *lo_f = tracking::describe(f[1].map);
  *up_r = tracking::describe(r[0].map);
  *lo_r = tracking::describe(r[1].map);
}

static void check(const char* name, const Shot& s) {
  std::string uf, ur, lf, lr;
  expected(&uf, &ur, &lf, &lr);
  const photo::Image img = take(s);
  const photo::Result r = photo::read_track(img);
  if (const char* dir = getenv("PHOTO_DUMP")) {  // the photo and its mask, to look at
    char fn[256];
    snprintf(fn, sizeof fn, "%s/%s_raw.ppm", dir, name);  // as taken
    if (FILE* f = fopen(fn, "wb")) {
      fprintf(f, "P6 %d %d 255\n", img.w, img.h);
      for (int i = 0; i < img.w * img.h; i++) fwrite(&img.rgba[size_t(i) * 4], 1, 3, f);
      fclose(f);
    }
    snprintf(fn, sizeof fn, "%s/%s.ppm", dir, name);
    if (FILE* f = fopen(fn, "wb")) {
      fprintf(f, "P6 %d %d 255\n", img.w, img.h);
      for (int i = 0; i < img.w * img.h; i++) {
        uint8_t px[3] = {img.rgba[i * 4], img.rgba[i * 4 + 1], img.rgba[i * 4 + 2]};
        if (!r.mask.empty() && r.mask[i]) px[2] = 255;
        fwrite(px, 1, 3, f);
      }
      fclose(f);
    }
  }
  printf("%s: ok %d (%s), width %.1f px, k %.4f cm/px, tilt %.2e %.2e, %d edges, %d switches, %d loops\n",
         name, r.ok, r.why.c_str(), r.width_px, r.k, r.g, r.hh, int(r.edges.size()),
         int(r.switches.size()), int(r.loops.size()));
  printf("  cm/px %.4f (true %.4f)\n", r.k, 1 / g_ppc);
  for (const auto& f : r.fits)
    printf("  %s (scale %.3f, rms %.2f, closure %.2f)\n", tracking::describe(f.map).c_str(), f.scale,
           f.rms_cm, f.closure_cm);
  TEST_ASSERT_TRUE_MESSAGE(r.ok, name);
  TEST_ASSERT_EQUAL_INT_MESSAGE(2, int(r.switches.size()), name);
  TEST_ASSERT_EQUAL_INT_MESSAGE(2, int(r.fits.size()), name);
  int up = 0, low = 0;
  for (const auto& f : r.fits) {
    const std::string d = tracking::describe(f.map);
    up += same_lap(uf, d) || same_lap(ur, d);
    low += same_lap(lf, d) || same_lap(lr, d);
  }
  TEST_ASSERT_EQUAL_INT_MESSAGE(1, up, name);
  TEST_ASSERT_EQUAL_INT_MESSAGE(1, low, name);
  TEST_ASSERT_EQUAL_INT_MESSAGE(2, r.layout.switches, name);
}

void test_photo_from_above() { check("from above", Shot{}); }

void test_photo_tilted() {
  Shot s;
  s.tilt_deg = 15;
  s.tilt_dir = 0.7f;
  s.rot = 0.4f;
  s.zoom = 0.7f;
  s.seed = 2;
  check("tilted", s);
}

void test_photo_dim_and_noisy() {
  Shot s;
  s.tilt_deg = 10;
  s.tilt_dir = 2.0f;
  s.rot = -1.2f;
  s.noise = 18;
  s.light = 0.5f;
  s.zoom = 0.8f;
  s.seed = 3;
  check("dim and noisy", s);
}

// The web UI's corrections: clicked samples decide track and floor; the brush paints over
// the mask (erasing a stretch of track leaves no closed loop); the JSON carries the layout.
void test_photo_hints_and_json() {
  const photo::Image img = take(Shot{});
  const photo::Result first = photo::read_track(img);
  TEST_ASSERT_TRUE(first.ok);
  const photo::Edge& e = first.edges[0];
  const int tx = int(e.x[e.x.size() / 2]), ty = int(e.y[e.y.size() / 2]);
  char js[256];
  snprintf(js, sizeof js, "{\"track\":[[%d,%d]],\"floor\":[[5,5],[1190,990]],\"width_cm\":6.4}", tx, ty);
  photo::Hints hints;
  std::string err;
  TEST_ASSERT_TRUE_MESSAGE(photo::parse_hints(js, img.w, img.h, &hints, &err), err.c_str());
  TEST_ASSERT_EQUAL_INT(1, int(hints.track.size()));
  TEST_ASSERT_EQUAL_INT(2, int(hints.floor.size()));
  const photo::Result r = photo::read_track(img, hints);
  TEST_ASSERT_TRUE_MESSAGE(r.ok, r.why.c_str());
  TEST_ASSERT_EQUAL_INT(2, r.layout.switches);
  const std::string out = photo::result_json(r);
  TEST_ASSERT_TRUE(out.rfind("{\"ok\":true,", 0) == 0);
  TEST_ASSERT_TRUE(out.find("\"layout\":\"frozen 1\\u000a") != std::string::npos);
  TEST_ASSERT_TRUE(out.find("\"geometry\":{") != std::string::npos);
  TEST_ASSERT_TRUE(out.find("\"pieces\":\"s4 L8 s4 L8\"") != std::string::npos);
  // a floor brush across the track: no loop any more
  snprintf(js, sizeof js, "{\"brush\":[[%d,%d,%d,2]]}", tx, ty, int(first.width_px * 1.5f));
  TEST_ASSERT_TRUE(photo::parse_hints(js, img.w, img.h, &hints, &err));
  const photo::Result cut = photo::read_track(img, hints);
  printf("cut: ok %d (%s), %d loops\n", cut.ok, cut.why.c_str(), int(cut.loops.size()));
  TEST_ASSERT_TRUE(cut.ok);  // the other loop still closes
  TEST_ASSERT_EQUAL_INT(1, int(cut.loops.size()));
  TEST_ASSERT_TRUE(cut.why.find("track end") != std::string::npos);
  // ... and with both loops cut, nothing to make a layout of
  snprintf(js, sizeof js, "{\"brush\":[[%d,%d,%d,2]]}", int(first.switches[0].px),
           int(first.switches[0].py), int(first.width_px * 1.5f));
  TEST_ASSERT_TRUE(photo::parse_hints(js, img.w, img.h, &hints, &err));
  const photo::Result none = photo::read_track(img, hints);
  printf("none: ok %d (%s) at %.0f,%.0f r %.0f: %d edges %d switches %d loops, painted %d\n", none.ok,
         none.why.c_str(), first.switches[0].px, first.switches[0].py, first.width_px * 1.5f,
         int(none.edges.size()), int(none.switches.size()), int(none.loops.size()),
         int(std::count(hints.paint.begin(), hints.paint.end(), 2)));
  for (const auto& f : none.fits) printf("  %s\n", tracking::describe(f.map).c_str());
  TEST_ASSERT_FALSE(none.ok);
  TEST_ASSERT_TRUE(photo::result_json(none).rfind("{\"ok\":false,", 0) == 0);
  // bad hints
  TEST_ASSERT_FALSE(photo::parse_hints("{\"track\":5}", img.w, img.h, &hints, &err));
  TEST_ASSERT_FALSE(photo::parse_hints("[1,2", img.w, img.h, &hints, &err));
  TEST_ASSERT_TRUE(photo::parse_hints("", img.w, img.h, &hints, &err));
}

static std::string data_path(const char* name) {
  std::string path = __FILE__;
  return path.substr(0, path.find_last_of('/')) + "/../data/" + name;
}

// A real phone photo of the figure 8 (test/data/photo_fig8.jpg, 1381 x 1600, as the web
// page sends it): light wooden floor, a train standing on the upper loop, loose pieces
// beside it. Both loops and both switches; the lower loop exactly as learned by driving
// (s4 L8 s4 L8), the upper one with the junction pair. Its edge near the photo's border
// reads a piece or two as R56 where the learned map has R40, so instead of the pieces
// the test drives on it: the recorded runs locate on it as on the learned map.
void test_photo_real_figure8() {
  photo::Image img;
  {
    FILE* f = fopen(data_path("photo_fig8.jpg").c_str(), "rb");
    TEST_ASSERT_NOT_NULL(f);
    std::vector<uint8_t> bytes;
    uint8_t b[65536];
    for (size_t n; (n = fread(b, 1, sizeof b, f)) > 0;) bytes.insert(bytes.end(), b, b + n);
    fclose(f);
    std::string err;
    TEST_ASSERT_TRUE_MESSAGE(photo::decode_image(bytes.data(), bytes.size(), &img, &err), err.c_str());
    TEST_ASSERT_EQUAL(1381, img.w);
    TEST_ASSERT_EQUAL(1600, img.h);
    std::string why;  // not a photo / too large: refused, nothing decoded
    photo::Image no;
    TEST_ASSERT_FALSE(photo::decode_image(b, 100, &no, &why));
    TEST_ASSERT_FALSE(photo::decode_image(bytes.data(), bytes.size(), &no, &why, 1000));
    printf("refused: %s\n", why.c_str());
  }
  const photo::Result r = photo::read_track(img);
  printf("real photo: ok %d (%s), width %.1f px, %.4f cm/px, %d switches, %d loops\n", r.ok,
         r.why.c_str(), r.width_px, r.k, int(r.switches.size()), int(r.fits.size()));
  std::string lower, upper;
  for (const auto& f : r.fits) {
    const std::string d = tracking::describe(f.map);
    printf("  %s (scale %.3f, rms %.2f, closure %.2f)\n", d.c_str(), f.scale, f.rms_cm, f.closure_cm);
    (d.find('P') != std::string::npos || d.find('Q') != std::string::npos ? upper : lower) = d;
  }
  TEST_ASSERT_TRUE(r.ok);
  TEST_ASSERT_TRUE(r.layout.ok);
  TEST_ASSERT_EQUAL(2, r.layout.routes);
  TEST_ASSERT_EQUAL(2, r.layout.switches);
  TEST_ASSERT_TRUE(lower == "s4 L8 s4 L8" || lower == "s4 R8 s4 R8");
  TEST_ASSERT_TRUE(upper.find("P2") != std::string::npos || upper.find("Q2") != std::string::npos);

  // drive on it: the gyro scale and speed model as the device learned them on run 22 / 33
  std::string learned, speed;
  {
    tracking::Pipeline p;
    TEST_ASSERT_TRUE(tracking::replay_csv_file(p, data_path("run_022.csv").c_str()));
    learned = p.save_layout();
    tracking::Pipeline q;
    TEST_ASSERT_TRUE(tracking::replay_csv_file(q, data_path("run_033.csv").c_str()));
    speed = q.speed.save();
  }
  const std::string layout = learned.substr(0, learned.find('\n') + 1) + r.layout.text;
  for (const char* run : {"run_033.csv", "run_022.csv"}) {
    tracking::Pipeline p;
    TEST_ASSERT_TRUE(p.load_layout(layout));
    p.set_frozen(true);
    p.speed.load(speed.c_str());
    long n_on = 0, sure = 0;
    double off_s = -1, since = -1;
    tracking::replay_csv_file(p, data_path(run).c_str(), [&](const tracking::Pipeline& q,
                                                            const tracking::Sample&) {
      auto& w = const_cast<tracking::Pipeline&>(q);
      const double t = q.last_t_us() / 1e6 - 1.5;
      if (!q.gloc.on_loop()) {  // sure for 4 s: kept to the one loop it is on
        int seg, dir;
        if (!q.gloc.sure() || q.yaw.stationary()) since = -1;
        else if (since < 0) since = t;
        if (since < 0 || t - since < 4) return;
        if (q.gloc.best_run() < 0 || !q.gloc.best_seg(&seg, &dir)) return;
        int hits = 0;
        tracking::LoopPath l;
        for (const auto& x : q.gloc.loops())
          if (x.find(seg, dir) >= 0) ++hits, l = x;
        if (hits == 1) w.gloc.set_loop(&l);
        return;
      }
      if (off_s < 0) ++n_on, sure += q.gloc.sure();
      if (q.gloc.off_loop() && off_s < 0) off_s = t;
    });
    printf("  %s on the real photo's map: sure %.1f %% on its loop, off it at %.1f s\n", run,
           n_on ? 100.0 * sure / n_on : 0.0, off_s);
    TEST_ASSERT_TRUE(n_on > 0);
    TEST_ASSERT_TRUE(sure > n_on * 9 / 10);
    if (run[5] == '3') TEST_ASSERT_TRUE(off_s < 0);  // run 33 stays on the upper loop
    else TEST_ASSERT_TRUE(off_s > 0);                // run 22 leaves it
  }
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_photo_from_above);
  RUN_TEST(test_photo_tilted);
  RUN_TEST(test_photo_dim_and_noisy);
  RUN_TEST(test_photo_hints_and_json);
  RUN_TEST(test_photo_real_figure8);
  return UNITY_END();
}
