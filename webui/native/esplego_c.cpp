// C ABI over lib/tracking: see esplego_c.h. No C++ exception crosses it.
#include "esplego_c.h"

#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "api_json.h"
#include "json_out.h"
#include "photo.h"
#include "photo_decode.h"
#include "photo_json.h"
#include "pipeline.h"
#include "replay_csv.h"
#include "run_summary.h"

using namespace tracking;

struct EspPipeline {
  Pipeline p;
  std::vector<Segment> curves;  // segments() keeps only the recent ones
  uint32_t seen = 0;

  void collect() { collect_curves(p, &seen, &curves); }
};

namespace {

void fill(const Pipeline& p, EspState* o) {
  const TrainPose t = train_pose(p);
  *o = EspState();
  o->t_us = p.last_t_us();
  o->x = t.x;
  o->y = t.y;
  o->hdg = t.hdg;
  o->on = t.on;
  o->unsure = t.unsure;
  o->sure = p.gloc.sure();
  o->stationary = p.yaw.stationary();
  o->speed_cms = p.speed_now();
  o->level = p.drive_known() ? p.drive_level() : -1.0f;
  o->heading_deg = p.yaw.heading_deg();
  o->layout_version = p.layout_version();
  o->geometry_stamp = geometry_stamp(p);
  o->located_route = p.located_route();
  o->frozen = p.frozen();
}

char* dup(const std::string& s) {
  char* r = static_cast<char*>(malloc(s.size() + 1));
  if (r) memcpy(r, s.c_str(), s.size() + 1);
  return r;
}

}  // namespace

extern "C" {

EspPipeline* esp_pipeline_new(void) {
  try {
    return new EspPipeline();
  } catch (...) {
    return nullptr;
  }
}

void esp_pipeline_free(EspPipeline* h) { delete h; }

void esp_set_calibration(EspPipeline* h, const float* bias, const float* up) {
  if (h && bias && up) h->p.yaw.set_calibration(bias, up);
}

void esp_feed(EspPipeline* h, int64_t t_us, float gx, float gy, float gz, float ax, float ay,
              float az) {
  if (!h) return;
  try {
    Sample s;
    s.t_us = t_us;
    s.gx = gx; s.gy = gy; s.gz = gz;
    s.ax = ax; s.ay = ay; s.az = az;
    h->p.feed(s);
    h->collect();
  } catch (...) {
  }
}

void esp_set_drive(EspPipeline* h, int32_t known, int32_t pct, float level) {
  if (h) h->p.set_drive(known != 0, pct, level);
}

int32_t esp_load_layout(EspPipeline* h, const char* utf8) {
  if (!h || !utf8) return 0;
  try {
    return h->p.load_layout(utf8) ? 1 : 0;
  } catch (...) {
    return 0;
  }
}

char* esp_save_layout(EspPipeline* h) {
  if (!h) return nullptr;
  try {
    return dup(h->p.save_layout());
  } catch (...) {
    return nullptr;
  }
}

char* esp_geometry_json(EspPipeline* h) {
  if (!h) return nullptr;
  try {
    return dup(geometry_json(h->p));
  } catch (...) {
    return nullptr;
  }
}

int32_t esp_state(EspPipeline* h, EspState* out) {
  if (!h || !out) return 0;
  try {
    fill(h->p, out);
    return 1;
  } catch (...) {
    return 0;
  }
}

int32_t esp_segment_count(EspPipeline* h) { return h ? int32_t(h->curves.size()) : 0; }

int32_t esp_segment(EspPipeline* h, int32_t i, EspSegment* out) {
  if (!h || !out || i < 0 || i >= int32_t(h->curves.size())) return 0;
  const Segment& g = h->curves[size_t(i)];
  out->t_start_us = g.t_start_us;
  out->type = g.type == SegType::CURVE_L ? 1 : 2;
  out->pieces = g.pieces;
  out->angle_deg = g.angle_deg;
  out->mean_rate_dps = g.mean_rate;
  out->duration_s = g.duration_s;
  out->radius_cm = g.radius_cm_valid ? g.radius_cm : 0;
  out->kink = g.kink;
  out->wide = g.radius == Radius::R56;
  return 1;
}

int32_t esp_replay_file(EspPipeline* h, const char* path, float every_s, EspReplayCallback cb,
                        void* user) {
  if (!h || !path) return 0;
  try {
    const int64_t every_us = every_s > 0 ? int64_t(every_s * 1e6f) : 0;
    int64_t next = 0;
    bool first = true;
    h->seen = h->p.segment_count();
    EspState st;
    const bool ok = replay_csv_file(h->p, path, [&](const Pipeline& q, const Sample& s) {
      h->collect();
      if (!cb) return;
      if (first) { next = s.t_us; first = false; }
      if (s.t_us < next) return;
      next = s.t_us + every_us;
      fill(q, &st);
      cb(user, &st);
    });
    if (ok && cb) {  // the end state, whatever the step
      fill(h->p, &st);
      cb(user, &st);
    }
    return ok ? 1 : 0;
  } catch (...) {
    return 0;
  }
}

namespace {
char* photo_failed(const std::string& why) {
  tracking::JsonOut j;
  j.raw("{\"ok\":false,\"why\":");
  j.str(why.c_str());
  j.raw("}");
  return dup(j.s);
}

char* photo_map(const photo::Image& img, const char* hints_utf8) {
  photo::Hints hints;
  std::string err;
  if (!photo::parse_hints(hints_utf8 ? hints_utf8 : "", img.w, img.h, &hints, &err))
    return photo_failed(err);
  return dup(photo::result_json(photo::read_track(img, hints)));
}
}  // namespace

char* esp_photo_map(const uint8_t* rgba, int32_t w, int32_t h, const char* hints_utf8) {
  if (!rgba || w < 1 || h < 1 || w > 4000 || h > 4000) return nullptr;
  try {
    photo::Image img;
    img.w = w;
    img.h = h;
    img.rgba.assign(rgba, rgba + size_t(w) * size_t(h) * 4);
    return photo_map(img, hints_utf8);
  } catch (...) {
    return nullptr;
  }
}

char* esp_photo_map_file(const uint8_t* data, int32_t len, const char* hints_utf8) {
  if (!data || len < 1) return nullptr;
  try {
    photo::Image img;
    std::string err;
    if (!photo::decode_image(data, size_t(len), &img, &err)) return photo_failed(err);
    return photo_map(img, hints_utf8);
  } catch (...) {
    return nullptr;
  }
}

void esp_free(void* p) { free(p); }

}  // extern "C"
