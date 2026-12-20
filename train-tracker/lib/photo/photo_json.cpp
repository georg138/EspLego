#include "photo_json.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>

#include "api_json.h"
#include "json_out.h"
#include "pipeline.h"

namespace photo {

namespace {

// A small JSON reader: enough for the hints (numbers, arrays, objects; strings skipped).
struct J {
  enum T { NUL, NUM, STR, ARR, OBJ, BOOL } t = NUL;
  double n = 0;
  std::string s;
  std::vector<J> a;
  std::vector<std::pair<std::string, J>> o;
  const J* get(const char* k) const {
    for (const auto& kv : o)
      if (kv.first == k) return &kv.second;
    return nullptr;
  }
};

struct Reader {
  const char* p;
  const char* end;
  int depth = 0;
  void ws() {
    while (p < end && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r')) ++p;
  }
  bool lit(const char* w) {
    const size_t n = strlen(w);
    if (size_t(end - p) < n || strncmp(p, w, n) != 0) return false;
    p += n;
    return true;
  }
  bool str(std::string* out) {
    if (p >= end || *p != '"') return false;
    ++p;
    while (p < end && *p != '"') {
      if (*p == '\\') {
        ++p;
        if (p >= end) return false;
        if (*p == 'u') {
          if (end - p < 5) return false;
          p += 4;
          out->push_back('?');
        } else {
          const char c = *p == 'n' ? '\n' : *p == 't' ? '\t' : *p == 'r' ? '\r' : *p;
          out->push_back(c);
        }
        ++p;
        continue;
      }
      out->push_back(*p++);
    }
    if (p >= end) return false;
    ++p;
    return true;
  }
  bool value(J* v) {
    if (++depth > 32) return false;
    ws();
    if (p >= end) return false;
    bool ok = true;
    if (*p == '{') {
      v->t = J::OBJ;
      ++p;
      ws();
      if (p < end && *p == '}') {
        ++p;
      } else {
        for (;;) {
          ws();
          std::string k;
          if (!str(&k)) return false;
          ws();
          if (p >= end || *p != ':') return false;
          ++p;
          J x;
          if (!value(&x)) return false;
          v->o.push_back({k, std::move(x)});
          ws();
          if (p < end && *p == ',') { ++p; continue; }
          if (p < end && *p == '}') { ++p; break; }
          return false;
        }
      }
    } else if (*p == '[') {
      v->t = J::ARR;
      ++p;
      ws();
      if (p < end && *p == ']') {
        ++p;
      } else {
        for (;;) {
          J x;
          if (!value(&x)) return false;
          v->a.push_back(std::move(x));
          ws();
          if (p < end && *p == ',') { ++p; continue; }
          if (p < end && *p == ']') { ++p; break; }
          return false;
        }
      }
    } else if (*p == '"') {
      v->t = J::STR;
      ok = str(&v->s);
    } else if (lit("true")) {
      v->t = J::BOOL, v->n = 1;
    } else if (lit("false")) {
      v->t = J::BOOL, v->n = 0;
    } else if (lit("null")) {
      v->t = J::NUL;
    } else {
      char* e = nullptr;
      std::string num(p, std::min<size_t>(size_t(end - p), 40));
      v->n = strtod(num.c_str(), &e);
      if (e == num.c_str()) return false;
      v->t = J::NUM;
      p += e - num.c_str();
    }
    --depth;
    return ok;
  }
};

bool points(const J* arr, std::vector<Px>* out, int w, int h) {
  if (!arr) return true;
  if (arr->t != J::ARR) return false;
  for (const J& e : arr->a) {
    if (e.t != J::ARR || e.a.size() < 2 || e.a[0].t != J::NUM || e.a[1].t != J::NUM) return false;
    const int x = int(e.a[0].n), y = int(e.a[1].n);
    if (x >= 0 && y >= 0 && x < w && y < h) out->push_back({x, y});
  }
  return true;
}

}  // namespace

bool parse_hints(const std::string& json, int w, int h, Hints* out, std::string* err) {
  *out = Hints();
  if (json.find_first_not_of(" \t\r\n") == std::string::npos) return true;
  Reader rd{json.data(), json.data() + json.size()};
  J root;
  if (!rd.value(&root) || root.t != J::OBJ) {
    *err = "hints: not a JSON object";
    return false;
  }
  if (!points(root.get("track"), &out->track, w, h) || !points(root.get("floor"), &out->floor, w, h) ||
      !points(root.get("flip"), &out->flip, w, h)) {
    *err = "hints: points must be [[x,y],..]";
    return false;
  }
  if (const J* b = root.get("brush")) {
    if (b->t != J::ARR) {
      *err = "hints: brush must be [[x,y,r,v],..]";
      return false;
    }
    for (const J& c : b->a) {
      if (c.t != J::ARR || c.a.size() < 4) {
        *err = "hints: brush must be [[x,y,r,v],..]";
        return false;
      }
      if (out->paint.empty()) out->paint.assign(size_t(w) * h, 0);
      const float cx = float(c.a[0].n), cy = float(c.a[1].n), r = std::min(200.0f, float(c.a[2].n));
      const uint8_t v = c.a[3].n == 2 ? 2 : 1;
      for (int y = std::max(0, int(cy - r)); y <= std::min(h - 1, int(cy + r)); y++)
        for (int x = std::max(0, int(cx - r)); x <= std::min(w - 1, int(cx + r)); x++)
          if ((x - cx) * (x - cx) + (y - cy) * (y - cy) <= r * r) out->paint[size_t(y) * w + x] = v;
    }
  }
  if (const J* v = root.get("width_cm"))
    if (v->t == J::NUM && v->n > 1 && v->n < 20) out->track_width_cm = float(v->n);
  if (const J* v = root.get("focal"))
    if (v->t == J::NUM && v->n > 0.2 && v->n < 5) out->focal = float(v->n);
  return true;
}

std::string result_json(const Result& r) {
  tracking::JsonOut j;
  j.raw("{");
  j.key("ok"), j.boolean(r.ok), j.raw(",");
  j.key("why"), j.str(r.why.c_str()), j.raw(",");
  j.key("w"), j.integer(r.w), j.raw(",");
  j.key("h"), j.integer(r.h), j.raw(",");
  j.key("width_px"), j.num(r.width_px), j.raw(",");
  j.key("cm_per_px"), j.num(r.k, 4), j.raw(",");
  j.key("tilt_deg"), j.num(std::atan(std::sqrt(std::max(0.0f, r.stretch * r.stretch - 1))) * 57.29578f), j.raw(",");
  // mask: run lengths, floor first
  j.key("mask"), j.raw("[");
  {
    bool first = true;
    uint8_t cur = 0;
    long run = 0;
    for (size_t i = 0; i < r.mask.size(); i++) {
      if (r.mask[i] == cur) {
        ++run;
        continue;
      }
      j.sep(first), j.integer(run);
      cur = r.mask[i];
      run = 1;
    }
    if (!r.mask.empty()) j.sep(first), j.integer(run);
  }
  j.raw("],");
  j.key("lines"), j.raw("[");
  {
    bool first = true;
    for (const Edge& e : r.edges) {
      j.sep(first);
      j.raw("[");
      bool f2 = true;
      for (size_t i = 0; i < e.x.size(); i += 3) {
        j.sep(f2), j.integer(long(e.x[i])), j.raw(","), j.integer(long(e.y[i]));
      }
      j.raw("]");
    }
  }
  j.raw("],");
  j.key("switches"), j.raw("[");
  {
    bool first = true;
    for (const Switch& s : r.switches) {
      j.sep(first);
      j.fmt("{\"x\":%.0f,\"y\":%.0f,\"px\":%.0f,\"py\":%.0f}", double(s.x), double(s.y), double(s.px), double(s.py));
    }
  }
  j.raw("],");
  j.key("loops"), j.raw("[");
  {
    bool first = true;
    for (const tracking::FitResult& f : r.fits) {
      j.sep(first);
      j.raw("{");
      j.key("ok"), j.boolean(f.ok), j.raw(",");
      j.key("why"), j.str(f.why.c_str()), j.raw(",");
      j.key("pieces"), j.str(f.ok ? tracking::describe(f.map).c_str() : ""), j.raw(",");
      j.key("rms"), j.num(f.rms_cm, 2), j.raw(",");
      j.key("closure"), j.num(f.closure_cm, 2), j.raw(",");
      j.key("track"), j.raw("[");
      bool f2 = true;
      if (f.ok && f.scale > 0) {
        const auto& el = f.map.elems();
        for (int e = 0; e < int(el.size()); e++) {
          const int kind = !el[e].curve ? 0 : (el[e].sw || el[e].pair) ? 3 : el[e].wide ? 2 : 1;
          const int n = std::max(1, int(el[e].len_cm / 2));
          for (int k = 0; k < n; k++) {
            float x, y, hd, px, py;
            f.map.point_at(e, float(k) / n, &x, &y, &hd);
            r.to_px((x + f.start_x) / f.scale, (y + f.start_y) / f.scale, &px, &py);
            j.sep(f2);
            j.fmt("[%.0f,%.0f,%d]", double(px), double(py), kind);
          }
        }
      }
      j.raw("]}");
    }
  }
  j.raw("],");
  j.key("routes"), j.integer(r.layout.routes), j.raw(",");
  j.key("switch_count"), j.integer(r.layout.switches), j.raw(",");
  j.key("layout"), j.str(r.layout.ok ? r.layout.text.c_str() : ""), j.raw(",");
  j.key("geometry");
  if (r.layout.ok) {
    tracking::Pipeline p;
    if (p.load_layout(r.layout.text)) j.raw(tracking::geometry_json(p).c_str());
    else j.raw("null");
  } else {
    j.raw("null");
  }
  j.raw("}");
  return j.s;
}

}  // namespace photo
