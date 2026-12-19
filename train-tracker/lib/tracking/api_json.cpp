#include "api_json.h"

#include <algorithm>
#include <array>
#include <cmath>

#include "json_out.h"

namespace tracking {

TrainPose train_pose(const Pipeline& p) {
  const TrackMap& M = p.map;
  const LapFinder& F = p.lapfind;
  const TrackLayout& L = p.layout;
  const NewTrack& N = p.fresh;
  TrainPose r;
  if (!M.valid() && L.placed_count() == 0) return r;
  const int loc = p.located_route();
  const bool on_graph = p.gloc.sure();
  const int cur = loc >= 0 ? loc : L.find(M);
  bool trails = false;
  for (const auto& t : N.trails()) trails |= t.new_cm >= 60.0f || t.closed;
  const bool combined = ((trails || p.layout_loaded() || p.frozen() || !M.valid()) &&
                         L.placed_count() > 0) ||
                        (cur >= 0 && L.routes()[cur].placed &&
                         (L.placed_count() > 1 || !L.graph().switches().empty()));
  float x, y, h;
  auto disp = [&] { L.layout_to_display(x, y, h, &x, &y, &h); };
  bool on;
  if (combined && p.frozen() && p.gloc.best(&x, &y, &h)) {
    disp();
    on = true;
    r.unsure = !on_graph;
  } else if (combined && N.off() && N.pose(&x, &y, &h)) {
    disp();
    on = true;
  } else if (combined && on_graph && p.gloc.best(&x, &y, &h)) {
    disp();
    on = true;
  } else if (combined && N.state() == NewTrack::KNOWN && N.pose(&x, &y, &h)) {
    disp();
    on = true;
  } else {
    on = loc >= 0 ? p.train_on_route(&x, &y, &h) : F.found() && p.train_on_map(&x, &y, &h);
    if (on && combined) {
      if (cur >= 0 && L.routes()[cur].placed) L.to_display(cur, x, y, h, &x, &y, &h);
      else on = false;
    }
  }
  r.on = on;
  r.x = x;
  r.y = y;
  r.hdg = h;
  return r;
}

void fill_state(const Pipeline& p, ApiState* o) {
  o->pose = train_pose(p);
  o->sure = p.gloc.sure();
  o->stationary = p.yaw.stationary();
  o->speed_cms = p.speed_now();
  o->speed_from_drive = p.speed_from_drive();
  o->heading_deg = p.yaw.heading_deg();
  o->located_route = p.located_route();
  o->layout_version = p.layout_version();
  o->frozen = p.frozen();
  o->layout_loaded = p.layout_loaded();
  o->mismatch = p.layout_mismatch();
  o->full = p.layout_full();
  o->has_station = p.has_station();
  o->station_x = p.station_x();
  o->station_y = p.station_y();
  o->fresh_state = int(p.fresh.state());
  o->model_k = p.speed.k();
  o->model_c = p.speed.c();
  o->model_samples = p.speed.samples();
  o->drive_level = p.drive_known() ? p.drive_level() : -1.0f;
  o->geo = geometry_stamp(p);
}

void fill_trains(const Fleet& f, ApiState* o) {
  o->n_trains = Fleet::kTrains;
  for (int i = 0; i < Fleet::kTrains; i++) {
    const Pipeline& p = f.train(i);
    TrainInfo& t = o->trains[i];
    t.pose = train_pose(p);
    t.sure = p.gloc.sure();
    t.stationary = p.yaw.stationary();
    t.speed_cms = p.speed_now();
    t.heading_deg = p.yaw.heading_deg();
    t.located_route = p.located_route();
    t.model_k = p.speed.k();
    t.model_c = p.speed.c();
    t.model_samples = p.speed.samples();
  }
}

static void drive_json(JsonOut& j, const DriveInfo& s) {
  j.key("drive"); j.raw("{");
  j.key("enabled"); j.boolean(s.drive_enabled); j.raw(",");
  j.key("linked"); j.boolean(s.linked); j.raw(",");
  j.key("auto"); j.boolean(s.is_auto); j.raw(",");
  j.key("held"); j.boolean(s.held); j.raw(",");
  j.key("program"); j.boolean(s.program); j.raw(",");
  j.key("target"); j.integer(s.target); j.raw(",");
  j.key("hubNo"); j.integer(s.drive_hub); j.raw(",");
  j.key("cruise"); j.integer(s.cruise); j.raw(",");
  j.key("nose"); j.integer(s.nose_cm); j.raw(",");
  j.key("tail"); j.integer(s.tail_cm); j.raw(",");
  j.key("hub"); j.raw("{");
  j.key("connected"); j.boolean(s.hub_connected); j.raw(",");
  j.key("mode"); j.integer(s.hub_mode); j.raw(",");
  j.key("knob"); j.integer(s.hub_knob); j.raw(",");
  j.key("effective"); j.integer(s.hub_effective); j.raw(",");
  j.key("power"); j.integer(s.hub_power); j.raw(",");
  j.key("batteryMv"); j.integer(s.battery_mv); j.raw(",");
  j.key("min"); j.integer(s.hub_min); j.raw(",");
  j.key("max"); j.integer(s.hub_max);
  j.raw("},");
  j.key("powerMode"); j.boolean(s.power_mode); j.raw(",");
  j.key("limitMin"); j.integer(s.limit_min); j.raw(",");
  j.key("limitMax"); j.integer(s.limit_max); j.raw(",");
  j.key("stop"); j.raw("{");
  j.key("state"); j.integer(s.stop_state); j.raw(",");
  // kind of the stop it heads for: station, split (a switch's points end) or trail
  const char* kind = s.stop_key < 0 ? "none" : s.stop_key == kGateKey ? "gate" : s.stop_key == kStationKey ? "station"
                     : s.stop_key % 3 == 0 ? "split" : "trail";
  j.key("kind"); j.str(kind); j.raw(",");
  j.key("dist"); j.num(s.stop_dist_cm); j.raw(",");
  j.key("waitLeft"); j.num(s.wait_left_s); j.raw(",");
  j.key("coast"); j.num(s.coast_cm);
  j.raw("},");
  j.key("cal"); j.raw("{");
  j.key("active"); j.boolean(s.cal_active); j.raw(",");
  j.key("pct"); j.integer(s.cal_pct); j.raw(",");
  j.key("step"); j.integer(s.cal_step); j.raw(",");
  j.key("steps"); j.integer(s.cal_steps); j.raw(",");
  j.key("done"); j.integer(s.cal_done); j.raw(",");
  j.key("curves"); j.integer(s.cal_curves);
  j.raw("}}");
}

std::string state_json(const ApiState& s) {
  JsonOut j;
  j.raw("{");
  j.key("up"); j.integer(long(s.uptime_ms)); j.raw(",");
  j.key("geo"); j.integer(long(s.geo)); j.raw(",");
  j.key("train"); j.raw("{");
  j.key("on"); j.boolean(s.pose.on); j.raw(",");
  j.key("unsure"); j.boolean(s.pose.unsure); j.raw(",");
  j.key("x"); j.num(s.pose.x); j.raw(",");
  j.key("y"); j.num(s.pose.y); j.raw(",");
  j.key("hdg"); j.num(s.pose.hdg); j.raw(",");
  j.key("sure"); j.boolean(s.sure); j.raw(",");
  j.key("stationary"); j.boolean(s.stationary); j.raw(",");
  j.key("speed"); j.num(s.speed_cms); j.raw(",");
  j.key("speedFromDrive"); j.boolean(s.speed_from_drive); j.raw(",");
  j.key("heading"); j.num(s.heading_deg); j.raw(",");
  j.key("route"); j.integer(s.located_route); j.raw(",");
  j.key("level"); j.num(s.drive_level);
  j.raw("},");
  drive_json(j, s);
  j.raw(",");
  j.key("model"); j.raw("{");
  j.key("k"); j.num(s.model_k, 3); j.raw(",");
  j.key("c"); j.num(s.model_c, 2); j.raw(",");
  j.key("samples"); j.integer(s.model_samples);
  j.raw("},");
  j.key("map"); j.raw("{");
  j.key("version"); j.integer(long(s.layout_version)); j.raw(",");
  j.key("frozen"); j.boolean(s.frozen); j.raw(",");
  j.key("loaded"); j.boolean(s.layout_loaded); j.raw(",");
  j.key("mismatch"); j.boolean(s.mismatch); j.raw(",");
  j.key("full"); j.boolean(s.full); j.raw(",");
  j.key("fresh"); j.integer(s.fresh_state); j.raw(",");
  j.key("station");
  if (s.has_station) {
    j.raw("["); j.num(s.station_x); j.raw(","); j.num(s.station_y); j.raw("]");
  } else {
    j.raw("null");
  }
  j.raw("},");
  j.key("rules"); j.raw("{");
  j.key("station"); j.boolean(s.auto_station); j.raw(",");
  j.key("split"); j.boolean(s.auto_split); j.raw(",");
  j.key("trail"); j.boolean(s.auto_trail); j.raw(",");
  j.key("waitStation"); j.integer(s.wait_station_s); j.raw(",");
  j.key("waitSwitch"); j.integer(s.wait_switch_s); j.raw(",");
  j.key("gap"); j.integer(s.stop_gap_cm);
  j.raw("},");
  j.key("trains"); j.raw("[");
  for (int i = 0; i < s.n_trains && i < Fleet::kTrains; i++) {
    const TrainInfo& t = s.trains[i];
    if (i) j.raw(",");
    j.raw("{");
    j.key("id"); j.str(i == 0 ? "A" : "B"); j.raw(",");
    j.key("online"); j.boolean(t.online); j.raw(",");
    j.key("on"); j.boolean(t.pose.on); j.raw(",");
    j.key("unsure"); j.boolean(t.pose.unsure); j.raw(",");
    j.key("x"); j.num(t.pose.x); j.raw(",");
    j.key("y"); j.num(t.pose.y); j.raw(",");
    j.key("hdg"); j.num(t.pose.hdg); j.raw(",");
    j.key("sure"); j.boolean(t.sure); j.raw(",");
    j.key("stationary"); j.boolean(t.stationary); j.raw(",");
    j.key("speed"); j.num(t.speed_cms); j.raw(",");
    j.key("heading"); j.num(t.heading_deg); j.raw(",");
    j.key("route"); j.integer(t.located_route); j.raw(",");
    j.key("hubNo"); j.integer(t.hub); j.raw(",");
    j.key("batteryMv"); j.integer(t.node_battery_mv); j.raw(",");
    drive_json(j, i == 0 ? static_cast<const DriveInfo&>(s) : t.drive); j.raw(",");
    j.key("model"); j.raw("{");
    j.key("k"); j.num(t.model_k, 3); j.raw(",");
    j.key("c"); j.num(t.model_c, 2); j.raw(",");
    j.key("samples"); j.integer(t.model_samples);
    j.raw("}}");
  }
  j.raw("],");
  j.key("pair"); j.raw("{");
  j.key("state"); j.str(s.pair_state); j.raw(",");
  j.key("paused"); j.boolean(s.pair_paused); j.raw(",");
  j.key("text"); j.str(s.pair_text.c_str()); j.raw(",");
  j.key("switches"); j.raw("[");
  for (size_t i = 0; i < s.switch_holder.size(); i++) {
    if (i) j.raw(",");
    j.integer(s.switch_holder[i]);
  }
  j.raw("]},");
  j.key("device"); j.raw("{");
  j.key("recording"); j.boolean(s.recording); j.raw(",");
  j.key("recName"); j.str(s.rec_name); j.raw(",");
  j.key("recSeconds"); j.integer(long(s.rec_seconds)); j.raw(",");
  j.key("replay"); j.boolean(s.replay); j.raw(",");
  j.key("replayName"); j.str(s.replay_name); j.raw(",");
  j.key("replayProgress"); j.num(s.replay_progress, 2);
  j.raw("}}");
  return j.s;
}

std::string geometry_json(const Pipeline& p) {
  const TrackLayout& L = p.layout;
  JsonOut j;
  float rx, ry, rh;
  L.layout_to_display(1, 0, 0, &rx, &ry, &rh);  // the frame is a pure rotation
  const float rot = std::atan2(ry, rx);
  const bool layout = L.placed_count() > 0;

  float bx0 = L.min_x(), by0 = L.min_y(), bx1 = L.max_x(), by1 = L.max_y();
  // lines: the track graph, the merged routes if no graph, else the single lap
  std::vector<TrackLayout::Line> lap;
  const std::vector<TrackLayout::Line>* lines = &L.graph_lines();
  if (lines->empty()) lines = &L.merged();
  if (!layout && p.map.valid()) {
    const auto& E = p.map.elems();
    for (int i = 0; i < int(E.size()); i++) {
      const auto& e = E[i];
      if (e.len_cm <= 0) continue;
      const auto kind = !e.curve ? TrackLayout::STRAIGHT
                        : e.sw || e.pair ? TrackLayout::SWITCH
                        : e.wide ? TrackLayout::R56 : TrackLayout::R40;
      const int n = e.curve ? e.pieces * 4 : e.pieces;
      float px, py, ph;
      p.map.point_at(i, 0, &px, &py, &ph);
      for (int q = 1; q <= std::max(n, 1); q++) {
        float qx, qy, qh;
        p.map.point_at(i, float(q) / std::max(n, 1), &qx, &qy, &qh);
        lap.push_back({px, py, qx, qy, kind});
        px = qx;
        py = qy;
      }
    }
    lines = &lap;
    bx0 = p.map.min_x(); by0 = p.map.min_y(); bx1 = p.map.max_x(); by1 = p.map.max_y();
  }
  // new track (dead reckoning), not in the graph: counts into the bounds
  struct Tr { std::vector<std::array<float, 3>> pts; bool closed; };
  std::vector<Tr> trails;
  if (layout)
    for (const auto& t : p.fresh.trails()) {
      if (t.new_cm < 60.0f && !t.closed) continue;
      Tr o;
      o.closed = t.closed;
      for (const auto& q : t.pts) {
        if (q.known) continue;
        float dx, dy, dh;
        L.layout_to_display(q.x, q.y, q.h, &dx, &dy, &dh);
        o.pts.push_back({dx, dy, float(q.kind)});
        bx0 = std::min(bx0, dx); bx1 = std::max(bx1, dx);
        by0 = std::min(by0, dy); by1 = std::max(by1, dy);
      }
      trails.push_back(std::move(o));
    }

  j.raw("{");
  j.key("version"); j.integer(long(p.layout_version())); j.raw(",");
  j.key("rot"); j.num(rot, 5); j.raw(",");
  j.key("frozen"); j.boolean(p.frozen()); j.raw(",");
  j.key("photo"); j.boolean(p.from_photo()); j.raw(",");
  j.key("bounds"); j.raw("[");
  j.num(bx0); j.raw(","); j.num(by0); j.raw(","); j.num(bx1); j.raw(","); j.num(by1); j.raw("],");
  j.key("lines"); j.raw("[");
  bool first = true;
  for (const auto& l : *lines) {
    j.sep(first);
    j.raw("[");
    j.num(l.x0); j.raw(","); j.num(l.y0); j.raw(","); j.num(l.x1); j.raw(","); j.num(l.y1);
    j.fmt(",%d]", int(l.kind));
  }
  j.raw("],");
  j.key("switches"); j.raw("[");
  first = true;
  for (const auto& w : L.graph().switches()) {
    float dx, dy, dh;
    L.layout_to_display(w.x, w.y, 0, &dx, &dy, &dh);
    j.sep(first);
    j.raw("["); j.num(dx); j.raw(","); j.num(dy); j.raw("]");
  }
  j.raw("],");
  j.key("station");
  if (layout && p.has_station()) {
    float dx, dy, dh;
    L.layout_to_display(p.station_x(), p.station_y(), 0, &dx, &dy, &dh);
    j.raw("["); j.num(dx); j.raw(","); j.num(dy); j.raw("]");
  } else {
    j.raw("null");
  }
  j.raw(",");
  j.key("trails"); j.raw("[");
  first = true;
  for (const auto& t : trails) {
    j.sep(first);
    j.raw("{\"closed\":"); j.boolean(t.closed); j.raw(",\"pts\":[");
    bool f2 = true;
    for (const auto& q : t.pts) {
      j.sep(f2);
      j.raw("["); j.num(q[0]); j.raw(","); j.num(q[1]); j.fmt(",%d]", int(q[2]));
    }
    j.raw("]}");
  }
  j.raw("]}");
  return j.s;
}

uint32_t geometry_stamp(const Pipeline& p) {
  // FNV-style mix of what the geometry shows besides the layout itself
  uint32_t h = p.layout_version() * 2654435761u;
  size_t pts = 0;
  for (const auto& t : p.fresh.trails()) pts += t.pts.size() * 2 + (t.closed ? 1 : 0);
  h ^= uint32_t(pts) * 40503u;
  // a layout load does not bump layout_version(): look at the lines too
  uint32_t g = uint32_t(p.layout.routes().size());
  for (const auto& l : p.layout.graph_lines())
    g = g * 31u + uint32_t(std::lround((l.x1 + 3 * l.y1) * 10));
  h ^= g * 2246822519u;
  h ^= (p.frozen() ? 0x9e3779b9u : 0) ^ (p.has_station() ? 0x85ebca6bu : 0);
  h ^= uint32_t(std::lround(p.station_x() * 10)) * 31u ^ uint32_t(std::lround(p.station_y() * 10)) * 17u;
  return h;
}

}  // namespace tracking
