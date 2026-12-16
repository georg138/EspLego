#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include "fleet.h"
#include "pipeline.h"

namespace tracking {

// Where the train is on the map, display frame (the MAP screen's frame), in
// the order the screen decides it: on the track graph when sure, else on the
// route its recent curves match, else on the repeating lap.
struct TrainPose {
  bool on = false;
  bool unsure = false;  // still finding: drawn as a ring
  float x = 0, y = 0, hdg = 0;
};
TrainPose train_pose(const Pipeline& p);

// One train's drive (firmware).
struct DriveInfo {
  bool drive_enabled = false, linked = false, is_auto = false, held = false, program = false;
  int target = 0;
  int drive_hub = 0;
  int cruise = 0;
  int nose_cm = 0, tail_cm = 0;
  bool hub_connected = false;
  int hub_mode = 0, hub_knob = 0, hub_effective = 0, hub_power = 0;
  int battery_mv = 0, hub_min = 0, hub_max = 0;
  bool power_mode = false;
  int limit_min = 0, limit_max = 0;
  int stop_state = 0;                   // StationStop::State
  int stop_key = -1;                    // StopProgram::key(): -1 none, 1000 station, else switch*3+port
  float stop_dist_cm = 0, wait_left_s = 0, coast_cm = 0;
  bool cal_active = false;
  int cal_pct = 0, cal_step = 0, cal_steps = 0, cal_done = 0, cal_curves = 0;
};

// One train of the fleet, as /api/state's "trains" array lists it (A first).
struct TrainInfo {
  bool online = false;  // A: always; B: its node's packets are arriving
  TrainPose pose;
  bool sure = false;
  bool stationary = false;
  float speed_cms = 0;
  float heading_deg = 0;
  int located_route = -1;
  int hub = 0;          // the hub (1..5) this train is, 0 = none
  int node_battery_mv = 0;  // B: its node's battery
  DriveInfo drive;
  float model_k = 0, model_c = 0;
  int model_samples = 0;
};

// What the web UI shows live: plain values copied by the firmware from its
// drive / settings / recording state (the pipeline-derived ones are filled
// by fill_state()), so the JSON builder is host-testable.
// (The drive of train A is the state's own.)
struct ApiState : DriveInfo {
  // pipeline (fill_state)
  TrainPose pose;
  bool sure = false;
  bool stationary = false;
  float speed_cms = 0;
  bool speed_from_drive = false;
  float heading_deg = 0;
  int located_route = -1;
  uint32_t layout_version = 0;
  bool frozen = false, layout_loaded = false, mismatch = false, full = false;
  bool has_station = false;
  float station_x = 0, station_y = 0;   // layout frame
  int fresh_state = 0;                  // NewTrack::State
  float model_k = 0, model_c = 0;
  int model_samples = 0;
  float drive_level = -1;
  uint32_t uptime_ms = 0;
  uint32_t geo = 0;                     // changes when /api/geometry has changed
  // stop rules / settings
  bool auto_station = false, auto_split = false, auto_trail = false;
  int wait_station_s = 0, wait_switch_s = 0, stop_gap_cm = 0;
  // every train (A first); n_trains 0: not a fleet (the host's single pipeline)
  int n_trains = 0;
  TrainInfo trains[Fleet::kTrains];
  // two trains running together (coord::RunTrains)
  const char* pair_state = "off";       // off start place run fault
  bool pair_paused = false;
  std::string pair_text;
  std::vector<int> switch_holder;       // per switch: the train its crossing is given to, -1
  // device
  bool recording = false;
  const char* rec_name = "";
  uint32_t rec_seconds = 0;
  bool replay = false;
  const char* replay_name = "";
  float replay_progress = 0;
};

// The pipeline-derived fields.
void fill_state(const Pipeline& p, ApiState* out);

// The per-train fields of `trains` from the fleet (online/hub/battery are the caller's).
void fill_trains(const Fleet& f, ApiState* out);

// GET /api/state.
std::string state_json(const ApiState& s);

// GET /api/geometry: the layout as drawn (display frame), the same for the
// firmware and the web UI's native library:
//   {"version", "rot" (layout->display, radians), "bounds":[x0,y0,x1,y1],
//    "lines":[[x0,y0,x1,y1,kind]...] (0 straight,1 R40,2 R56,3 switch,4 stub),
//    "switches":[[x,y]...] (points ends), "station":[x,y]|null,
//    "trails":[{"closed","pts":[[x,y,kind]...]}] (new track not in the graph)}
std::string geometry_json(const Pipeline& p);

// Changes whenever geometry_json() would (layout, station, freeze, trails).
uint32_t geometry_stamp(const Pipeline& p);

}  // namespace tracking
