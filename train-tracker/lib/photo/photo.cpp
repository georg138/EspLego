#include "photo.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>

namespace photo {

namespace {

// Where the centre line forks, measured back to the switch's points end (cm): the S-bend's
// branch is a track's width away from the straight route at the end of its out-bend (20.6
// cm), and the two bands' middle line forks a little before that.
constexpr float kForkToPointsCm = 14.0f;

using Mask = std::vector<uint8_t>;

// ---- binary morphology (square window, separable running counts) ----
void box(Mask& m, int w, int h, int r, bool erode) {
  if (r <= 0) return;
  Mask t(m.size());
  std::vector<int> pre(std::max(w, h) + 1);
  // rows
  for (int y = 0; y < h; y++) {
    pre[0] = 0;
    for (int x = 0; x < w; x++) pre[x + 1] = pre[x] + m[size_t(y) * w + x];
    for (int x = 0; x < w; x++) {
      const int a = std::max(0, x - r), b = std::min(w - 1, x + r);
      const int s = pre[b + 1] - pre[a];
      t[size_t(y) * w + x] = erode ? s == b - a + 1 : s > 0;
    }
  }
  // columns
  for (int x = 0; x < w; x++) {
    pre[0] = 0;
    for (int y = 0; y < h; y++) pre[y + 1] = pre[y] + t[size_t(y) * w + x];
    for (int y = 0; y < h; y++) {
      const int a = std::max(0, y - r), b = std::min(h - 1, y + r);
      const int s = pre[b + 1] - pre[a];
      m[size_t(y) * w + x] = erode ? s == b - a + 1 : s > 0;
    }
  }
}

struct Comp {
  int area = 0, perim = 0;
  bool border = false;
};

// 4-connected components of pixels equal to `val`; labels (-1 elsewhere)
std::vector<Comp> components(const Mask& m, int w, int h, uint8_t val, std::vector<int>* label) {
  label->assign(m.size(), -1);
  std::vector<Comp> out;
  std::vector<int> stack;
  for (int i = 0; i < w * h; i++) {
    if (m[i] != val || (*label)[i] >= 0) continue;
    Comp c;
    const int id = int(out.size());
    stack.push_back(i);
    (*label)[i] = id;
    while (!stack.empty()) {
      const int p = stack.back();
      stack.pop_back();
      ++c.area;
      const int x = p % w, y = p / w;
      if (x == 0 || y == 0 || x == w - 1 || y == h - 1) c.border = true;
      const int nb[4] = {x > 0 ? p - 1 : -1, x < w - 1 ? p + 1 : -1, y > 0 ? p - w : -1,
                         y < h - 1 ? p + w : -1};
      bool edge = false;
      for (int q : nb) {
        if (q < 0) continue;
        if (m[q] != val) {
          edge = true;
          continue;
        }
        if ((*label)[q] < 0) {
          (*label)[q] = id;
          stack.push_back(q);
        }
      }
      c.perim += edge;
    }
    out.push_back(c);
  }
  return out;
}

// Closing, holes filled, specks removed: the raw classification -> the track's mask.
void clean(Mask& m, int w, int h, int r, const Hints& hints) {
  box(m, w, h, r, false);
  box(m, w, h, r, true);
  if (hints.paint.size() == m.size())
    for (size_t i = 0; i < m.size(); i++)
      if (hints.paint[i]) m[i] = hints.paint[i] == 1;
  std::vector<int> lab;
  // holes (floor between the ties, glare): background not touching the border, small
  const auto holes = components(m, w, h, 0, &lab);
  const int hole_max = w * h / 500;
  for (int i = 0; i < w * h; i++)
    if (lab[i] >= 0 && !holes[lab[i]].border && holes[lab[i]].area < hole_max) m[i] = 1;
  // specks
  const auto parts = components(m, w, h, 1, &lab);
  const int speck = w * h / 400;
  for (int i = 0; i < w * h; i++)
    if (lab[i] >= 0 && parts[lab[i]].area < speck) m[i] = 0;
}

// How track-like a mask is: area in components that are long bands (width 2A/P of a few
// px to a fifteenth of the image, length P/2 over 8 widths).
// The track is a minor part of the photo (a figure 8 covers ~5-25 %), and mostly one piece.
float band_score(const Mask& m, int w, int h) {
  const long on = std::count(m.begin(), m.end(), 1);
  if (on > long(w) * h * 2 / 5 || on < long(w) * h / 200) return 0;
  std::vector<int> lab;
  float s = 0;
  for (const Comp& c : components(m, w, h, 1, &lab)) {
    if (c.perim <= 0) continue;
    const float width = 2.0f * c.area / c.perim, len = c.perim / 2.0f;
    if (width >= 3 && width <= std::min(w, h) / 15.0f && len > 8 * width) s = std::max(s, float(c.area));
  }
  return s;
}

struct Rgbf {
  float r, g, b;
};
float dist2(const Rgbf& a, const Rgbf& b) {
  return (a.r - b.r) * (a.r - b.r) + (a.g - b.g) * (a.g - b.g) + (a.b - b.b) * (a.b - b.b);
}

// Track or floor per pixel.
Mask classify(const Image& img, const Hints& hints) {
  const int w = img.w, h = img.h;
  // uneven light evened out: each pixel over the brightness around it (a wide box blur)
  std::vector<float> lum(size_t(w) * h), blur(size_t(w) * h);
  for (int i = 0; i < w * h; i++)
    lum[i] = 1.0f + img.rgba[size_t(i) * 4] + img.rgba[size_t(i) * 4 + 1] + img.rgba[size_t(i) * 4 + 2];
  {
    const int R = std::max(8, std::min(w, h) / 8);
    std::vector<double> pre(std::max(w, h) + 1);
    std::vector<float> t(lum.size());
    for (int y = 0; y < h; y++) {
      pre[0] = 0;
      for (int x = 0; x < w; x++) pre[x + 1] = pre[x] + lum[size_t(y) * w + x];
      for (int x = 0; x < w; x++) {
        const int a = std::max(0, x - R), b = std::min(w - 1, x + R);
        t[size_t(y) * w + x] = float((pre[b + 1] - pre[a]) / (b - a + 1));
      }
    }
    for (int x = 0; x < w; x++) {
      pre[0] = 0;
      for (int y = 0; y < h; y++) pre[y + 1] = pre[y] + t[size_t(y) * w + x];
      for (int y = 0; y < h; y++) {
        const int a = std::max(0, y - R), b = std::min(h - 1, y + R);
        blur[size_t(y) * w + x] = float((pre[b + 1] - pre[a]) / (b - a + 1));
      }
    }
  }
  double mean = 0;
  for (float v : blur) mean += v;
  mean /= std::max<size_t>(1, blur.size());
  // ... and a little blurred (a 5 x 5 mean: pixel noise would split the colour groups)
  std::vector<Rgbf> col(size_t(w) * h);
  {
    const int R = std::max(1, std::min(w, h) / 450);
    std::vector<Rgbf> t(col.size());
    for (int i = 0; i < w * h; i++) {
      const float k = float(mean) / blur[i];
      col[i] = {img.rgba[size_t(i) * 4] * k, img.rgba[size_t(i) * 4 + 1] * k, img.rgba[size_t(i) * 4 + 2] * k};
    }
    for (int pass = 0; pass < 2; pass++) {  // rows, then columns
      const int L = pass ? h : w, O = pass ? w : h, step = pass ? w : 1, ostep = pass ? 1 : w;
      for (int o = 0; o < O; o++) {
        Rgbf acc{0, 0, 0};
        int cnt = 0;
        auto at = [&](int i) -> Rgbf& { return col[size_t(o) * ostep + size_t(i) * step]; };
        for (int i = 0; i < std::min(L, R); i++) acc.r += at(i).r, acc.g += at(i).g, acc.b += at(i).b, ++cnt;
        for (int i = 0; i < L; i++) {
          if (i + R < L) acc.r += at(i + R).r, acc.g += at(i + R).g, acc.b += at(i + R).b, ++cnt;
          if (i - R - 1 >= 0) acc.r -= at(i - R - 1).r, acc.g -= at(i - R - 1).g, acc.b -= at(i - R - 1).b, --cnt;
          t[size_t(o) * ostep + size_t(i) * step] = {acc.r / cnt, acc.g / cnt, acc.b / cnt};
        }
      }
      col.swap(t);
    }
  }
  auto px = [&](int i) { return col[i]; };
  auto sample = [&](Px p) {  // 5 x 5 mean around a click
    Rgbf s{0, 0, 0};
    int n = 0;
    for (int dy = -2; dy <= 2; dy++)
      for (int dx = -2; dx <= 2; dx++) {
        const int x = p.x + dx, y = p.y + dy;
        if (x < 0 || y < 0 || x >= w || y >= h) continue;
        const Rgbf c = px(y * w + x);
        s.r += c.r, s.g += c.g, s.b += c.b, ++n;
      }
    if (n) s.r /= n, s.g /= n, s.b /= n;
    return s;
  };
  Mask m(size_t(w) * h, 0);
  if (!hints.track.empty() && !hints.floor.empty()) {  // the user's samples decide
    std::vector<Rgbf> t, f;
    for (Px p : hints.track) t.push_back(sample(p));
    for (Px p : hints.floor) f.push_back(sample(p));
    for (int i = 0; i < w * h; i++) {
      const Rgbf c = px(i);
      float bt = 1e30f, bf = 1e30f;
      for (const Rgbf& s : t) bt = std::min(bt, dist2(c, s));
      for (const Rgbf& s : f) bf = std::min(bf, dist2(c, s));
      m[i] = bt < bf;
    }
    return m;
  }
  // colour groups (k-means on every 7th pixel, deterministic start)
  constexpr int K = 4;
  std::vector<Rgbf> cen;
  {
    std::vector<Rgbf> pts;
    for (int i = 0; i < w * h; i += 7) pts.push_back(px(i));
    if (pts.empty()) return m;
    cen.push_back(pts[pts.size() / 2]);
    while (int(cen.size()) < K) {  // farthest point from the centres so far
      float best = -1;
      Rgbf far = pts[0];
      for (const Rgbf& p : pts) {
        float d = 1e30f;
        for (const Rgbf& c : cen) d = std::min(d, dist2(p, c));
        if (d > best) best = d, far = p;
      }
      cen.push_back(far);
    }
    for (int it = 0; it < 15; it++) {
      std::vector<Rgbf> sum(K, Rgbf{0, 0, 0});
      std::vector<int> cnt(K, 0);
      for (const Rgbf& p : pts) {
        int bi = 0;
        float bd = 1e30f;
        for (int k = 0; k < K; k++)
          if (dist2(p, cen[k]) < bd) bd = dist2(p, cen[k]), bi = k;
        sum[bi].r += p.r, sum[bi].g += p.g, sum[bi].b += p.b, ++cnt[bi];
      }
      for (int k = 0; k < K; k++)
        if (cnt[k]) cen[k] = {sum[k].r / cnt[k], sum[k].g / cnt[k], sum[k].b / cnt[k]};
    }
  }
  std::vector<uint8_t> group(size_t(w) * h);
  for (int i = 0; i < w * h; i++) {
    const Rgbf c = px(i);
    int bi = 0;
    float bd = 1e30f;
    for (int k = 0; k < K; k++)
      if (dist2(c, cen[k]) < bd) bd = dist2(c, cen[k]), bi = k;
    group[i] = uint8_t(bi);
  }
  auto nearest_group = [&](const Rgbf& c) {
    int bi = 0;
    float bd = 1e30f;
    for (int k = 0; k < K; k++)
      if (dist2(c, cen[k]) < bd) bd = dist2(c, cen[k]), bi = k;
    return bi;
  };
  // which groups are track: from the samples if any, else the set most like long bands
  int must = 0, never = 0;  // bit sets
  for (Px p : hints.track) must |= 1 << nearest_group(sample(p));
  for (Px p : hints.floor) never |= 1 << nearest_group(sample(p));
  const int r = std::max(2, std::min(w, h) / 250);
  int best_set = 0;
  float best = -1;
  for (int set = 1; set < (1 << K) - 1; set++) {
    if ((set & must) != must || (set & never)) continue;
    Mask t(size_t(w) * h);
    for (int i = 0; i < w * h; i++) t[i] = (set >> group[i]) & 1;
    clean(t, w, h, r, Hints());
    const float s = band_score(t, w, h);
    if (s > best) best = s, best_set = set;
  }
  for (int i = 0; i < w * h; i++) m[i] = (best_set >> group[i]) & 1;
  return m;
}

// 1D squared distance transform of f (Felzenszwalb & Huttenlocher).
void edt1(const float* f, int n, float* d, std::vector<int>& v, std::vector<float>& z) {
  int k = 0;
  v[0] = 0;
  z[0] = -1e30f;
  z[1] = 1e30f;
  for (int q = 1; q < n; q++) {
    float s;
    for (;;) {
      const int p = v[k];
      s = ((f[q] + float(q) * q) - (f[p] + float(p) * p)) / (2.0f * (q - p));
      if (s > z[k] || k == 0) break;
      --k;
    }
    if (s <= z[k]) {  // k == 0 and the parabola at q is lower everywhere
      v[0] = q;
      z[0] = -1e30f;
      z[1] = 1e30f;
      continue;
    }
    ++k;
    v[k] = q;
    z[k] = s;
    z[k + 1] = 1e30f;
  }
  k = 0;
  for (int q = 0; q < n; q++) {
    while (z[k + 1] < q) ++k;
    d[q] = (q - v[k]) * float(q - v[k]) + f[v[k]];
  }
}

// Distance to the nearest floor pixel (exact Euclidean, in px; outside the photo is floor).
std::vector<float> distance(const Mask& m, int w, int h) {
  const float kBig = 1e12f;
  const int n = std::max(w, h) + 2;
  std::vector<float> g(size_t(w) * h), f(n), d(n), z(n + 1);
  std::vector<int> v(n);
  for (int x = 0; x < w; x++) {  // columns, padded with floor at both ends
    f[0] = f[h + 1] = 0;
    for (int y = 0; y < h; y++) f[y + 1] = m[size_t(y) * w + x] ? kBig : 0;
    edt1(f.data(), h + 2, d.data(), v, z);
    for (int y = 0; y < h; y++) g[size_t(y) * w + x] = d[y + 1];
  }
  std::vector<float> out(size_t(w) * h);
  for (int y = 0; y < h; y++) {
    f[0] = f[w + 1] = 0;
    for (int x = 0; x < w; x++) f[x + 1] = g[size_t(y) * w + x];
    edt1(f.data(), w + 2, d.data(), v, z);
    for (int x = 0; x < w; x++) out[size_t(y) * w + x] = std::sqrt(d[x + 1]);
  }
  return out;
}

// Zhang-Suen thinning: the mask -> its one pixel wide centre line.
Mask thin(Mask m, int w, int h) {
  auto at = [&](int x, int y) -> int {
    return (x < 0 || y < 0 || x >= w || y >= h) ? 0 : m[size_t(y) * w + x];
  };
  std::vector<int> del;
  for (bool changed = true; changed;) {
    changed = false;
    for (int pass = 0; pass < 2; pass++) {
      del.clear();
      for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++) {
          if (!m[size_t(y) * w + x]) continue;
          const int p2 = at(x, y - 1), p3 = at(x + 1, y - 1), p4 = at(x + 1, y),
                    p5 = at(x + 1, y + 1), p6 = at(x, y + 1), p7 = at(x - 1, y + 1),
                    p8 = at(x - 1, y), p9 = at(x - 1, y - 1);
          const int b = p2 + p3 + p4 + p5 + p6 + p7 + p8 + p9;
          if (b < 2 || b > 6) continue;
          const int a = (!p2 && p3) + (!p3 && p4) + (!p4 && p5) + (!p5 && p6) + (!p6 && p7) +
                        (!p7 && p8) + (!p8 && p9) + (!p9 && p2);
          if (a != 1) continue;
          if (pass == 0 ? (p2 * p4 * p6 || p4 * p6 * p8) : (p2 * p4 * p8 || p2 * p6 * p8)) continue;
          del.push_back(y * w + x);
        }
      for (int i : del) m[i] = 0;
      changed = changed || !del.empty();
    }
  }
  return m;
}

const int kDx[8] = {1, 1, 0, -1, -1, -1, 0, 1};
const int kDy[8] = {0, -1, -1, -1, 0, 1, 1, 1};

// 0 -> 1 transitions around a skeleton pixel: 1 an end, 2 a line, 3+ a fork.
int crossings(const Mask& s, int w, int h, int x, int y) {
  int n = 0;
  for (int k = 0; k < 8; k++) {
    const int x0 = x + kDx[k], y0 = y + kDy[k], x1 = x + kDx[(k + 1) % 8], y1 = y + kDy[(k + 1) % 8];
    const bool a = x0 >= 0 && y0 >= 0 && x0 < w && y0 < h && s[size_t(y0) * w + x0];
    const bool b = x1 >= 0 && y1 >= 0 && x1 < w && y1 < h && s[size_t(y1) * w + x1];
    n += !a && b;
  }
  return n;
}
int neighbours(const Mask& s, int w, int h, int x, int y) {
  int n = 0;
  for (int k = 0; k < 8; k++) {
    const int xx = x + kDx[k], yy = y + kDy[k];
    n += xx >= 0 && yy >= 0 && xx < w && yy < h && s[size_t(yy) * w + xx];
  }
  return n;
}

// Pixels the thinning leaves at steps of the line (two neighbours touching each other):
// removed, so a line pixel has two neighbours and a fork three.
void unstep(Mask& s, int w, int h) {
  for (bool any = true; any;) {
    any = false;
    for (int y = 1; y < h - 1; y++)
      for (int x = 1; x < w - 1; x++) {
        const int i = y * w + x;
        if (!s[i] || neighbours(s, w, h, x, y) < 2 || crossings(s, w, h, x, y) != 1) continue;
        s[i] = 0;
        any = true;
      }
  }
}

// Spurs (short branches ending in nothing, from the thinning of corners and bumps) removed.
void prune(Mask& s, int w, int h, int max_len) {
  for (int round = 0; round < 3; round++) {
    bool any = false;
    for (int y = 0; y < h; y++)
      for (int x = 0; x < w; x++) {
        if (!s[size_t(y) * w + x] || neighbours(s, w, h, x, y) != 1) continue;
        std::vector<int> path{y * w + x};
        int cx = x, cy = y, px = -1, py = -1;
        bool fork = false;
        while (int(path.size()) <= max_len) {
          int nx = -1, ny = -1, cnt = 0;
          for (int k = 0; k < 8; k++) {
            const int xx = cx + kDx[k], yy = cy + kDy[k];
            if (xx < 0 || yy < 0 || xx >= w || yy >= h || !s[size_t(yy) * w + xx]) continue;
            if (xx == px && yy == py) continue;
            if (std::find(path.begin(), path.end(), yy * w + xx) != path.end()) continue;
            ++cnt;
            nx = xx, ny = yy;
          }
          if (cnt == 0) break;  // an isolated piece: leave it
          if (cnt > 1 || crossings(s, w, h, nx, ny) >= 3) {
            fork = true;
            break;
          }
          px = cx, py = cy;
          cx = nx, cy = ny;
          path.push_back(cy * w + cx);
        }
        if (fork) {
          for (int p : path) s[p] = 0;
          any = true;
        }
      }
    if (!any) break;
  }
}

float median(std::vector<float> v) {
  if (v.empty()) return 0;
  std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
  return v[v.size() / 2];
}

}  // namespace

void Result::to_cm(float x, float y, float* X, float* Y) const {
  const float px = x - cx, py = y - cy, d = 1.0f + g * px + hh * py;
  float qx = px / d, qy = py / d;
  const float n = std::hypot(g, hh);
  if (n > 0 && stretch != 1) {
    const float nx = g / n, ny = hh / n, a = (stretch - 1) * (qx * nx + qy * ny);
    qx += a * nx, qy += a * ny;
  }
  *X = k * qx;
  *Y = -k * qy;
}

void Result::to_px(float X, float Y, float* x, float* y) const {
  float qx = X / k, qy = -Y / k;
  const float n = std::hypot(g, hh);
  if (n > 0 && stretch != 1) {
    const float nx = g / n, ny = hh / n, a = (1 / stretch - 1) * (qx * nx + qy * ny);
    qx += a * nx, qy += a * ny;
  }
  const float d = 1.0f / (1.0f - g * qx - hh * qy);  // q = p / d
  *x = qx * d + cx;
  *y = qy * d + cy;
}

Result read_track(const Image& img, const Hints& hints, const tracking::FitParams& fp_in) {
  Result res;
  const int w = img.w, h = img.h;
  res.w = w;
  res.h = h;
  if (w < 64 || h < 64 || img.rgba.size() != size_t(w) * h * 4) {
    res.why = "no image";
    return res;
  }
  // 1. track or floor
  Mask m = classify(img, hints);
  clean(m, w, h, std::max(2, std::min(w, h) / 250), hints);
  res.mask = m;
  if (std::count(m.begin(), m.end(), 1) < w * h / 200) {
    res.why = "no track found: click on the track and on the floor";
    return res;
  }
  // 2. centre line and width
  const std::vector<float> dist = distance(m, w, h);
  Mask s = thin(m, w, h);
  {
    std::vector<float> wd;
    for (int i = 0; i < w * h; i++)
      if (s[i]) wd.push_back(2 * dist[i]);
    res.width_px = median(wd);
  }
  if (res.width_px < 4) {
    res.why = "the track is too thin in the photo: take it from nearer";
    return res;
  }
  unstep(s, w, h);
  prune(s, w, h, int(0.6f * res.width_px));  // longer spurs: below, as edges
  unstep(s, w, h);

  // forks: skeleton pixels with 3+ branches, grouped
  std::vector<int> node_of(size_t(w) * h, -1);
  struct Node {
    float x = 0, y = 0;
    int n = 0;
    std::vector<int> px;
    std::vector<std::pair<int, int>> ends;  // (edge, 0 = its a end / 1 = b end)
  };
  std::vector<Node> nodes;
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++) {
      const int i = y * w + x;
      if (!s[i] || node_of[i] >= 0 || crossings(s, w, h, x, y) < 3) continue;
      Node nd;
      std::vector<int> st{i};
      node_of[i] = int(nodes.size());
      while (!st.empty()) {
        const int p = st.back();
        st.pop_back();
        nd.px.push_back(p);
        nd.x += p % w, nd.y += p / w, ++nd.n;
        for (int k = 0; k < 8; k++) {
          const int xx = p % w + kDx[k], yy = p / w + kDy[k];
          if (xx < 0 || yy < 0 || xx >= w || yy >= h) continue;
          const int q = yy * w + xx;
          if (!s[q] || node_of[q] >= 0 || crossings(s, w, h, xx, yy) < 3) continue;
          node_of[q] = int(nodes.size());
          st.push_back(q);
        }
      }
      nd.x /= nd.n, nd.y /= nd.n;
      nodes.push_back(nd);
    }
  // edges: from each fork along the centre line to the next (or to a dead end)
  Mask seen(size_t(w) * h, 0);
  auto trace = [&](int start, int from_node) {
    Edge e;
    e.a = from_node;
    int cur = start;
    int prev = -1;
    for (;;) {
      seen[cur] = 1;
      e.x.push_back(float(cur % w));
      e.y.push_back(float(cur / w));
      int next = -1, hit = -1;
      for (int k = 0; k < 8; k++) {
        const int xx = cur % w + kDx[k], yy = cur / w + kDy[k];
        if (xx < 0 || yy < 0 || xx >= w || yy >= h) continue;
        const int q = yy * w + xx;
        if (!s[q] || q == prev) continue;
        if (node_of[q] >= 0) {
          if (node_of[q] != from_node || e.x.size() > 3) hit = node_of[q];
          continue;
        }
        if (!seen[q] && (next < 0 || (k % 2 == 0)))  // orthogonal steps first
          next = q;
      }
      if (hit >= 0 || next < 0) {
        e.b = hit;  // a fork, or -1: a dead end / back where it started
        break;
      }
      prev = cur;
      cur = next;
    }
    return e;
  };
  for (int n = 0; n < int(nodes.size()); n++)
    for (int p : nodes[n].px)
      for (int k = 0; k < 8; k++) {
        const int xx = p % w + kDx[k], yy = p / w + kDy[k];
        if (xx < 0 || yy < 0 || xx >= w || yy >= h) continue;
        const int q = yy * w + xx;
        if (!s[q] || node_of[q] >= 0 || seen[q]) continue;
        Edge e = trace(q, n);
        if (e.x.size() < 3) continue;
        res.edges.push_back(std::move(e));
      }
  // centre lines with no fork at all: a plain loop each
  for (int i = 0; i < w * h; i++)
    if (s[i] && !seen[i] && node_of[i] < 0) {
      Edge e = trace(i, -1);
      e.closed = e.x.size() > 20 && std::hypot(e.x.front() - e.x.back(), e.y.front() - e.y.back()) < 2;
      if (e.x.size() > 20) res.edges.push_back(std::move(e));
    }
  // spurs (short dead ends, from bumps of the band's edge) and tiny loops at a fork dropped;
  // a fork left with two edges joins them
  auto ends_of = [&](int n) {
    int c = 0;
    for (const Edge& e : res.edges) c += (e.a == n) + (e.b == n);
    return c;
  };
  const float spur = 2.5f * res.width_px;
  for (bool changed = true; changed;) {
    changed = false;
    for (size_t e = 0; e < res.edges.size(); e++) {
      const Edge& E = res.edges[e];
      const bool dead = !E.closed && ((E.a < 0) != (E.b < 0) || (E.a < 0 && E.b < 0));
      const bool tiny_loop = E.a >= 0 && E.a == E.b && E.x.size() < spur * 2;
      if ((dead && E.x.size() < spur) || tiny_loop) {
        res.edges.erase(res.edges.begin() + e);
        changed = true;
        break;
      }
    }
    if (changed) continue;
    for (int n = 0; n < int(nodes.size()) && !changed; n++) {
      if (ends_of(n) != 2) continue;
      int e1 = -1, e2 = -1;
      for (int e = 0; e < int(res.edges.size()); e++)
        if (res.edges[e].a == n || res.edges[e].b == n) (e1 < 0 ? e1 : e2) = e;
      if (e2 < 0) {  // one edge round from the fork back to it: a plain loop
        res.edges[e1].a = res.edges[e1].b = -1;
        res.edges[e1].closed = true;
        changed = true;
        break;
      }
      // only a line through: two branches leaving the fork the same way (what is left of a
      // switch) would make a hairpin no train drives; they end there instead
      auto away = [&](const Edge& E, bool at_a) {
        const int len = int(E.x.size()), j = std::min(len - 1, int(res.width_px));
        const float x = at_a ? E.x[j] : E.x[len - 1 - j], y = at_a ? E.y[j] : E.y[len - 1 - j];
        return std::make_pair(x - nodes[n].x, y - nodes[n].y);
      };
      const auto u1 = away(res.edges[e1], res.edges[e1].a == n), u2 = away(res.edges[e2], res.edges[e2].a == n);
      if (u1.first * u2.first + u1.second * u2.second > 0) {
        for (int e : {e1, e2}) {
          if (res.edges[e].a == n) res.edges[e].a = -1;
          if (res.edges[e].b == n) res.edges[e].b = -1;
        }
        changed = true;
        break;
      }
      Edge A = res.edges[e1], B = res.edges[e2];
      if (A.a == n) {  // A to end at n
        std::reverse(A.x.begin(), A.x.end());
        std::reverse(A.y.begin(), A.y.end());
        std::swap(A.a, A.b);
      }
      if (B.b == n) {  // B to start at n
        std::reverse(B.x.begin(), B.x.end());
        std::reverse(B.y.begin(), B.y.end());
        std::swap(B.a, B.b);
      }
      A.x.insert(A.x.end(), B.x.begin(), B.x.end());
      A.y.insert(A.y.end(), B.y.begin(), B.y.end());
      A.b = B.b;
      if (A.a == n) A.a = -1;
      if (A.b == n) A.b = -1;
      res.edges.erase(res.edges.begin() + std::max(e1, e2));
      res.edges.erase(res.edges.begin() + std::min(e1, e2));
      res.edges.push_back(A);
      changed = true;
    }
  }
  for (int e = 0; e < int(res.edges.size()); e++) {
    if (res.edges[e].a >= 0) nodes[res.edges[e].a].ends.push_back({e, 0});
    if (res.edges[e].b >= 0) nodes[res.edges[e].b].ends.push_back({e, 1});
  }

  // 3. tilt and scale. A photo at a tilt maps the floor by X = k x / d, Y = -k y / d with
  // d = 1 + g x + h y: lengths in px grow with about d^1.5 (1/d^2 along the tilt, 1/d across),
  // so width^(2/3) is fitted linearly in x and y.
  // The width at the sleepers: between them the floor shows up to the rails, so within a
  // sleeper pitch or two along the centre line the upper part (70th percentile: a sleeper,
  // not the noise of the band's edge) counts.
  std::vector<float> win;
  auto sleeper_width = [&](const Edge& e, int i) {
    const int k = std::max(2, int(0.5f * res.width_px)), n = int(e.x.size());
    win.clear();
    for (int j = std::max(0, i - k); j <= std::min(n - 1, i + k); j++)
      win.push_back(2 * dist[size_t(e.y[j]) * w + size_t(e.x[j])]);
    const size_t at = win.size() * 7 / 10;
    std::nth_element(win.begin(), win.begin() + at, win.end());
    return win[at];
  };
  {
    std::vector<float> wd;
    for (const Edge& e : res.edges)
      for (size_t i = 0; i < e.x.size(); i += 3) wd.push_back(sleeper_width(e, int(i)));
    if (!wd.empty()) res.width_px = median(wd);
  }
  {
    double s00 = 0, s01 = 0, s02 = 0, s11 = 0, s12 = 0, s22 = 0, t0 = 0, t1 = 0, t2 = 0;
    for (const Edge& e : res.edges)
      for (size_t i = 0; i < e.x.size(); i += 3) {
        bool near = false;  // forks widen the band: not there
        for (const Node& nd : nodes)
          near = near || std::hypot(nd.x - e.x[i], nd.y - e.y[i]) < 2 * res.width_px;
        if (near) continue;
        const double x = e.x[i] - w / 2.0, y = e.y[i] - h / 2.0,
                     v = std::pow(double(sleeper_width(e, int(i))), 2.0 / 3);
        s00 += 1, s01 += x, s02 += y, s11 += x * x, s12 += x * y, s22 += y * y;
        t0 += v, t1 += x * v, t2 += y * v;
      }
    // solve [s00 s01 s02; s01 s11 s12; s02 s12 s22] [A B C] = [t0 t1 t2] (Cramer)
    const double det = s00 * (s11 * s22 - s12 * s12) - s01 * (s01 * s22 - s12 * s02) +
                       s02 * (s01 * s12 - s11 * s02);
    double A = std::pow(res.width_px, 2.0 / 3), B = 0, C = 0;
    if (s00 > 50 && std::fabs(det) > 1e-6) {
      A = (t0 * (s11 * s22 - s12 * s12) - s01 * (t1 * s22 - s12 * t2) + s02 * (t1 * s12 - s11 * t2)) / det;
      B = (s00 * (t1 * s22 - s12 * t2) - t0 * (s01 * s22 - s12 * s02) + s02 * (s01 * t2 - t1 * s02)) / det;
      C = (s00 * (s11 * t2 - t1 * s12) - s01 * (s01 * t2 - t1 * s02) + t0 * (s01 * s12 - s11 * s02)) / det;
    }
    // no more than +-40 % across the photo (else a poor fit: no tilt)
    if (A <= 1 || std::fabs(B / A) * w > 0.4 || std::fabs(C / A) * h > 0.4)
      A = std::pow(res.width_px, 2.0 / 3), B = C = 0;
    res.cx = w / 2.0f;
    res.cy = h / 2.0f;
    res.g = float(B / A);
    res.hh = float(C / A);
    // the tilt: tan = focal x |grad d|; the floor is foreshortened along it by its cos
    const float t = hints.focal * std::max(w, h) * std::hypot(res.g, res.hh);
    res.stretch = std::sqrt(1 + t * t);
    // the width at the centre (across and along the tilt: their geometric mean)
    res.k = hints.track_width_cm / float(std::pow(A, 1.5)) / std::sqrt(res.stretch);
  }

  // 4. switches: forks with three branches; the points face the branch opposite the others
  std::vector<int> sw_of(nodes.size(), -1);
  for (int n = 0; n < int(nodes.size()); n++) {
    const Node& nd = nodes[n];
    if (nd.ends.size() == 2 || nd.ends.size() < 2) continue;  // not a switch (see below)
    if (nd.ends.size() > 3) {
      res.why = "a crossing or two switches too close together: not supported";
      return res;
    }
    float ux[3], uy[3];
    for (int i = 0; i < 3; i++) {
      const Edge& e = res.edges[nd.ends[i].first];
      const bool at_a = nd.ends[i].second == 0;
      const int len = int(e.x.size());
      const int j = std::min(len - 1, int(2 * res.width_px));
      const float x = at_a ? e.x[j] : e.x[len - 1 - j], y = at_a ? e.y[j] : e.y[len - 1 - j];
      const float d = std::max(1e-3f, std::hypot(x - nd.x, y - nd.y));
      ux[i] = (x - nd.x) / d;
      uy[i] = (y - nd.y) / d;
    }
    int stem = 0;
    float best = -1e9f;
    for (int i = 0; i < 3; i++) {
      const int j = (i + 1) % 3, k = (i + 2) % 3;
      float bx = ux[j] + ux[k], by = uy[j] + uy[k];
      const float bl = std::max(1e-3f, std::hypot(bx, by));
      const float sc = -(ux[i] * bx + uy[i] * by) / bl;
      if (sc > best) best = sc, stem = i;
    }
    for (Px f : hints.flip)
      if (std::hypot(f.x - nd.x, f.y - nd.y) < 3 * res.width_px) stem = (stem + 1) % 3;
    Switch sw;
    sw.x = nd.x;
    sw.y = nd.y;
    const float fork_px = kForkToPointsCm / std::max(1e-3f, res.k);
    sw.px = nd.x + ux[stem] * fork_px;
    sw.py = nd.y + uy[stem] * fork_px;
    for (int i = 0; i < 3; i++) sw.edges[i] = nd.ends[(stem + i) % 3].first;
    {  // the straight branch stays on the line of the points, the diverging one is a track
       // width or more off it a bit past the fork
      auto pt = [&](int slot, int idx) {  // idx px along the edge from this fork
        const Edge& e = res.edges[nd.ends[slot].first];
        const int len = int(e.x.size()), j = std::max(0, std::min(len - 1, idx));
        const bool at_a = nd.ends[slot].second == 0;
        return std::make_pair(at_a ? e.x[j] : e.x[len - 1 - j], at_a ? e.y[j] : e.y[len - 1 - j]);
      };
      const int slen = int(res.edges[nd.ends[stem].first].x.size());
      const int i2 = std::min(slen / 2, int(4 * res.width_px)), i1 = std::max(0, i2 - int(1.5f * res.width_px));
      const auto s1 = pt(stem, i1), s2 = pt(stem, i2);
      float lx = s1.first - s2.first, ly = s1.second - s2.second;
      const float ll = std::max(1e-3f, std::hypot(lx, ly));
      lx /= ll, ly /= ll;
      auto off = [&](int slot) {
        const auto q = pt(slot, int(2.5f * res.width_px));
        return std::fabs((q.first - s2.first) * ly - (q.second - s2.second) * lx);
      };
      sw.diverging = off((stem + 1) % 3) > off((stem + 2) % 3) ? sw.edges[1] : sw.edges[2];
    }
    sw_of[n] = int(res.switches.size());
    res.switches.push_back(sw);
    std::rotate(nodes[n].ends.begin(), nodes[n].ends.begin() + stem, nodes[n].ends.end());
  }

  // two switches points to points (their stems are one edge): both points lie in its middle
  for (Switch& sw : res.switches) {
    const Edge& e = res.edges[sw.edges[0]];
    if (e.a < 0 || e.b < 0 || e.a == e.b) continue;
    int stems = 0;
    for (const Switch& o : res.switches) stems += o.edges[0] == sw.edges[0];
    if (stems != 2 || e.x.size() > 10 * res.width_px) continue;
    sw.px = e.x[e.x.size() / 2];
    sw.py = e.y[e.y.size() / 2];
  }

  // 5. drivable loops: into a switch at its points, out by either branch; in by a branch,
  // out at the points. Each edge at most once per loop.
  struct DirEdge {
    int e, dir;  // dir +1: a -> b
  };
  auto next_of = [&](const DirEdge& d) {
    std::vector<DirEdge> out;
    const Edge& e = res.edges[d.e];
    const int n = d.dir > 0 ? e.b : e.a;
    if (n < 0) {
      if (e.closed) out.push_back(d);  // a loop on its own
      return out;
    }
    const Node& nd = nodes[n];
    const int end = d.dir > 0 ? 1 : 0;
    int slot = -1;
    for (int i = 0; i < int(nd.ends.size()); i++)
      if (nd.ends[i].first == d.e && nd.ends[i].second == end) slot = i;
    if (slot < 0 || nd.ends.size() != 3) return out;
    std::vector<int> go = slot == 0 ? std::vector<int>{1, 2} : std::vector<int>{0};
    for (int t : go) out.push_back({nd.ends[t].first, nd.ends[t].second == 0 ? +1 : -1});
    return out;
  };
  std::set<std::vector<int>> have;
  for (int e0 = 0; e0 < int(res.edges.size()) && int(res.loops.size()) < 6; e0++) {
    std::vector<DirEdge> path{{e0, +1}};
    std::vector<int> used(res.edges.size(), 0);
    used[e0] = 1;
    // depth-first over the choices at switches facing the train
    std::vector<std::vector<DirEdge>> choices{next_of(path[0])};
    while (!path.empty() && int(res.loops.size()) < 6) {
      if (choices.back().empty()) {
        used[path.back().e] = 0;
        path.pop_back();
        choices.pop_back();
        continue;
      }
      const DirEdge d = choices.back().back();
      choices.back().pop_back();
      if (d.e == path[0].e && d.dir == path[0].dir) {  // round
        std::vector<int> key;
        for (const DirEdge& p : path) key.push_back(p.e);
        std::sort(key.begin(), key.end());
        if (have.insert(key).second) {
          std::vector<int> l;
          for (const DirEdge& p : path) l.push_back(p.dir > 0 ? p.e + 1 : -(p.e + 1));
          res.loops.push_back(l);
        }
        continue;
      }
      if (used[d.e] || path.size() > 24) continue;
      used[d.e] = 1;
      path.push_back(d);
      choices.push_back(next_of(d));
    }
  }
  if (res.loops.empty()) {
    res.why = "no closed loop found in the track";
    return res;
  }
  // Near a fork the centre line runs between the two tracks: those points are dropped and
  // the gap bridged by a curve with the headings at its ends (cubic Hermite), whose points
  // only keep the loop closed (weight 0: the pieces are fitted to the others).
  const float unsure_px = 1.6f * res.width_px;
  // two switches points to points (the figure 8's junction): between their forks the two
  // routes overlap and the centre line runs between them, so all of that is bridged but its
  // middle, where both switches' points are (the routes meet there, in the same heading)
  std::vector<uint8_t> shared(res.edges.size(), 0);
  for (size_t e = 0; e < res.edges.size(); e++) {
    int stems = 0;
    for (const Switch& sw : res.switches) stems += sw.edges[0] == int(e);
    shared[e] = stems == 2 && res.edges[e].x.size() < 10 * res.width_px;
  }
  for (const auto& l : res.loops) {
    std::vector<tracking::FitPt> pts;
    std::vector<uint8_t> bad;
    // the pixel chain's steps averaged out (an 8-connected chain is up to 8 % longer than the
    // line it follows, by its direction)
    std::vector<float> lx, ly;
    for (int ref : l) {
      const Edge& e = res.edges[std::abs(ref) - 1];
      const int n = int(e.x.size());
      for (int i = 0; i < n; i++) {
        const int j = ref > 0 ? i : n - 1 - i;
        lx.push_back(e.x[j]);
        ly.push_back(e.y[j]);
      }
    }
    std::vector<float> sx(lx.size()), sy(ly.size());
    {
      const int m = int(lx.size()), k = std::max(2, int(0.3f * res.width_px));
      for (int i = 0; i < m; i++) {
        float ax = 0, ay = 0;
        for (int j = -k; j <= k; j++) {
          ax += lx[((i + j) % m + m) % m];
          ay += ly[((i + j) % m + m) % m];
        }
        sx[i] = ax / (2 * k + 1);
        sy[i] = ay / (2 * k + 1);
      }
    }
    size_t li = 0;
    for (int ref : l) {
      const Edge& e = res.edges[std::abs(ref) - 1];
      const int n = int(e.x.size());
      for (int i = 0; i < n; i++, li++) {
        const int j = ref > 0 ? i : n - 1 - i;
        tracking::FitPt p;
        res.to_cm(sx[li], sy[li], &p.x, &p.y);
        pts.push_back(p);
        bool near = false;
        for (const Switch& sw : res.switches) near = near || std::hypot(e.x[j] - sw.x, e.y[j] - sw.y) < unsure_px;
        // where the band is wider than one track, two tracks overlap (beside a switch)
        const float expect = hints.track_width_cm / res.k *
                             std::pow(1 + res.g * (e.x[j] - res.cx) + res.hh * (e.y[j] - res.cy), 1.5f);
        const bool wide = 2 * dist[size_t(e.y[j]) * w + size_t(e.x[j])] > 1.2f * expect;
        const bool off_middle = shared[std::abs(ref) - 1] && std::abs(2 * j - n) > res.width_px;
        bad.push_back(near || wide || off_middle);
      }
    }
    const int n = int(pts.size());
    int first_good = -1;
    for (int i = 0; i < n && first_good < 0; i++)
      if (!bad[i]) first_good = i;
    if (first_good < 0) continue;
    std::vector<tracking::FitPt> out;
    const int look = std::max(3, int(res.width_px * 0.8f));  // px points to take a heading over
    for (int c = 0; c < n;) {
      const int i = (first_good + c) % n;
      if (!bad[i]) {
        out.push_back(pts[i]);
        ++c;
        continue;
      }
      int run = 0;  // the gap: from the last good point to the next
      while (c + run < n && bad[(first_good + c + run) % n]) ++run;
      const int i0 = (first_good + c - 1 + n) % n, i1 = (first_good + c + run) % n;
      const tracking::FitPt p0 = pts[i0], p1 = pts[i1];
      const tracking::FitPt q0 = pts[(i0 - look + n) % n], q1 = pts[(i1 + look) % n];
      const float L = std::hypot(p1.x - p0.x, p1.y - p0.y);
      float t0x = p0.x - q0.x, t0y = p0.y - q0.y, t1x = q1.x - p1.x, t1y = q1.y - p1.y;
      const float l0 = std::max(1e-3f, std::hypot(t0x, t0y)), l1 = std::max(1e-3f, std::hypot(t1x, t1y));
      t0x *= L / l0, t0y *= L / l0, t1x *= L / l1, t1y *= L / l1;
      const int steps = std::max(2, int(L / 0.5f));
      for (int k = 1; k < steps; k++) {
        const float t = float(k) / steps, t2 = t * t, t3 = t2 * t;
        const float h00 = 2 * t3 - 3 * t2 + 1, h10 = t3 - 2 * t2 + t, h01 = -2 * t3 + 3 * t2, h11 = t3 - t2;
        out.push_back({h00 * p0.x + h10 * t0x + h01 * p1.x + h11 * t1x,
                       h00 * p0.y + h10 * t0y + h01 * p1.y + h11 * t1y, 0.0f});
      }
      c += run;
    }
    res.loops_cm.push_back(std::move(out));
  }
  for (const Switch& sw : res.switches) {
    tracking::FitPt p;
    res.to_cm(sw.px, sw.py, &p.x, &p.y);
    res.points_cm.push_back(p);
  }

  // 6. pieces and layout
  tracking::FitParams fp = fp_in;
  // the scale from the track's width is good to ~10 % (sleeper gaps, the band's edge), the
  // same for all loops; then each loop within 4 % of that (what the tilt model misses)
  fp.scale_lo = 0.85f;
  fp.scale_hi = 1.15f;
  fp.loop_scale = 0.04f;
  fp.scale_step = 0.005f;
  fp.switch_near_cm = std::max(fp.switch_near_cm, 15.0f);
  // where each loop takes a switch's diverging branch: an S-bend there
  // (out of the switch along it: facing, into it: trailing)
  std::vector<std::vector<tracking::MustSwitch>> must(res.loops.size());
  for (size_t i = 0; i < res.loops.size(); i++)
    for (int ref : res.loops[i]) {
      const int e = std::abs(ref) - 1;
      const int from = ref > 0 ? res.edges[e].a : res.edges[e].b,
                to = ref > 0 ? res.edges[e].b : res.edges[e].a;
      for (int n : {from, to}) {
        const int k = n >= 0 ? sw_of[n] : -1;
        if (k < 0 || res.switches[k].diverging != e) continue;
        must[i].push_back({res.points_cm[k].x, res.points_cm[k].y, n == from});
      }
    }
  res.fits = tracking::fit_loops(res.loops_cm, res.points_cm, must, fp);
  res.layout = tracking::photo_layout(res.fits);
  res.ok = res.layout.ok;
  if (!res.ok) {
    res.why = res.layout.why;
  } else {  // ends of track no loop runs through: worth a look (a gap, or something on it?)
    int ends = 0;
    for (const Edge& e : res.edges) ends += e.closed ? 0 : (e.a < 0) + (e.b < 0);
    if (ends) {
      char b[96];
      snprintf(b, sizeof b, "%d track end%s: a gap, or something on the track?", ends, ends > 1 ? "s" : "");
      res.why = b;
    }
  }
  return res;
}

}  // namespace photo
