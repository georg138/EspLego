#include "api.h"

#include <M5Unified.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

#include <algorithm>

#include "api_json.h"
#include "app.h"
#include "drive.h"
#include "nodes.h"
#include "sdlog.h"

namespace api {
namespace {

using tracking::Command;

constexpr uint32_t kStateMs = 200;     // 5 Hz
constexpr uint32_t kGeometryMs = 500;  // trails grow while driving: not more often
constexpr int kQueueLen = 8;

QueueHandle_t g_queue = nullptr;
SemaphoreHandle_t g_lock = nullptr;
std::string g_state, g_geo;  // under g_lock
bool g_have_state = false;
uint32_t g_last_state = 0, g_last_geo = 0;
uint32_t g_geo_stamp = 0;
bool g_geo_valid = false;

struct Lock {
  Lock() { xSemaphoreTake(g_lock, portMAX_DELAY); }
  ~Lock() { xSemaphoreGive(g_lock); }
};

void fill_device(tracking::ApiState* s) {
  s->uptime_ms = millis();
  s->drive_enabled = drive::enabled();
  s->linked = drive::linked();
  s->is_auto = drive::is_auto();
  s->held = drive::held();
  s->program = drive::program();
  s->target = drive::target();
  s->drive_hub = g_settings.drive_hub;
  s->cruise = g_settings.cruise;
  const auto& h = drive::hub();
  s->hub_connected = drive::linked() && h.connected;
  s->hub_mode = int(h.mode);
  s->hub_knob = h.knob;
  s->hub_effective = h.effective;
  s->hub_power = h.power;
  s->battery_mv = h.battery_mv;
  s->hub_min = h.min_power;
  s->hub_max = h.max_power;
  s->power_mode = drive::power_mode();
  s->limit_min = drive::limit_min();
  s->limit_max = drive::limit_max();
  const auto& sp = drive::stops();
  s->stop_state = int(sp.stop().state());
  s->stop_key = sp.key();
  s->stop_dist_cm = sp.distance();
  s->wait_left_s = sp.stop().wait_left_s();
  s->coast_cm = sp.stop().coast_cm();
  s->cal_active = drive::cal_active();
  s->cal_pct = drive::cal_pct();
  s->cal_step = drive::cal_step();
  s->cal_steps = drive::cal_steps();
  s->cal_done = drive::cal_done_here();
  s->cal_curves = drive::cal_curves();
  s->auto_station = g_settings.auto_station;
  s->auto_split = g_settings.auto_split;
  s->auto_trail = g_settings.auto_trail;
  s->wait_station_s = g_settings.wait_station_s;
  s->wait_switch_s = g_settings.wait_switch_s;
  s->stop_gap_cm = g_settings.stop_gap_cm;
  s->recording = sdlog::recording();
  s->rec_name = sdlog::recording() ? sdlog::rec_name() : "";
  s->rec_seconds = sdlog::recording() ? sdlog::rec_seconds() : 0;
  s->replay = g_replay.loaded;
  s->replay_name = g_replay.loaded ? g_replay.name : "";
  s->replay_progress = g_replay.progress;
}

// The same actions as the touch screens (ui.cpp), through the same calls.
void run(const Command& c) {
  const bool hub_ok = drive::linked() && drive::hub().connected;
  switch (c.type) {
    case Command::AUTO:
      if (hub_ok) drive::set_auto(c.a != 0);
      break;
    case Command::TARGET:
      if (hub_ok) drive::set_target(c.a);
      break;
    case Command::STOP:
      if (hub_ok) drive::stop();
      break;
    case Command::CRUISE:
      g_settings.cruise = c.a;
      app_settings_changed();
      break;
    case Command::HUB:
      drive::set_auto(false);  // the other train is the knob's again
      g_settings.drive_hub = c.a;
      app_settings_changed();
      break;
    case Command::LIMITS:
      if (drive::power_mode()) drive::set_limits(c.a, c.b);
      break;
    case Command::CAL:
      if (c.a) {
        if (hub_ok) drive::start_cal();
      } else {
        drive::stop_cal();
      }
      break;
    case Command::MODEL_FORGET:
      drive::forget_model();
      break;
    case Command::RULE:
      (c.a == 0 ? g_settings.auto_station : c.a == 1 ? g_settings.auto_split : g_settings.auto_trail) =
          c.b != 0;
      app_settings_changed();
      break;
    case Command::WAIT:
      (c.a == 0 ? g_settings.wait_station_s : g_settings.wait_switch_s) = c.b;
      app_settings_changed();
      break;
    case Command::GAP:
      g_settings.stop_gap_cm = c.a;
      app_settings_changed();
      break;
    case Command::MAP_CLEAR:
      g_fleet.clear_map();
      break;
    case Command::MAP_FREEZE:
      if (g_pipe.layout.placed_count() > 0) g_fleet.set_frozen(c.a != 0);
      break;
    case Command::STATION_SET: {
      // snapped onto the nearest track point, like a long press on the map
      float px, py, ph, k;
      if (g_pipe.gloc.nearest(c.x, c.y, 0, 30.0f, 90, &px, &py, &ph, &k)) g_pipe.set_station(px, py);
      break;
    }
    case Command::STATION_CLEAR:
      g_pipe.clear_station();
      break;
    case Command::REC:
      if (!c.a) sdlog::stop_recording();
      else app_rec_start();
      break;
    case Command::LAPMARK:
      g_pipe.lap_mark();
      break;
    case Command::LAYOUT_LOAD:
      app_load_layout(c.text);
      break;
    default:
      break;
  }
}

}  // namespace

void begin() {
  if (g_queue) return;
  g_queue = xQueueCreate(kQueueLen, sizeof(Command*));
  g_lock = xSemaphoreCreateMutex();
}

void publish() {
  const uint32_t now = millis();
  if (g_have_state && now - g_last_state < kStateMs) return;
  g_last_state = now;
  if (!g_geo_valid || now - g_last_geo >= kGeometryMs) {
    const uint32_t stamp = tracking::geometry_stamp(g_pipe);
    if (!g_geo_valid || stamp != g_geo_stamp) {
      std::string geo = tracking::geometry_json(g_pipe);
      Lock l;
      g_geo.swap(geo);
      g_geo_stamp = stamp;
      g_geo_valid = true;
    }
    g_last_geo = now;
  }
  tracking::ApiState s;
  tracking::fill_state(g_pipe, &s);
  tracking::fill_trains(g_fleet, &s);
  s.trains[0].online = true;
  s.trains[0].hub = g_settings.drive_hub;
  const nodes::Info ni = nodes::info();
  s.trains[1].online = ni.online;
  s.trains[1].hub = g_settings.drive_hub_b;
  s.trains[1].battery_mv = ni.battery_mv;
  fill_device(&s);
  s.geo = g_geo_stamp;  // what /api/geometry serves now, not what it would
  std::string j = tracking::state_json(s);
  Lock l;
  g_state.swap(j);
  g_have_state = true;
}

void drain() {
  if (!g_queue) return;
  Command* c;
  while (xQueueReceive(g_queue, &c, 0) == pdTRUE) {
    run(*c);
    delete c;
  }
}

bool state(std::string* out) {
  if (!g_lock) return false;
  Lock l;
  if (!g_have_state) return false;
  *out = g_state;
  return true;
}

bool geometry(std::string* out) {
  if (!g_lock) return false;
  Lock l;
  if (!g_geo_valid) return false;
  *out = g_geo;
  return true;
}

bool submit(Command* c) {
  if (!g_queue || xQueueSend(g_queue, &c, 0) != pdTRUE) {
    delete c;
    return false;
  }
  return true;
}

}  // namespace api
