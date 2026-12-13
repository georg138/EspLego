#pragma once
#include <string>

#include "fleet.h"
#include "pipeline.h"
#include "settings.h"

// State shared between main.cpp (data flow) and ui.cpp (screens). Everything
// here is touched only from the main loop task.
struct ReplayState {
  bool active = false;   // still reading the file
  bool loaded = false;   // pipeline holds replay data (live samples are ignored)
  int speed = 1;         // 1, 4 or 16
  char name[32] = "";
  float progress = 0;    // 0..1
};

// Two trains on one layout: train A (index 0) is the one this CoreS3 rides (g_pipe, as always),
// train B (index 1) is fed by the StickS3 node (src/nodes). Layout-wide actions (reset, clear,
// freeze, load/save) go through g_fleet so both trains follow.
extern tracking::Fleet g_fleet;
extern tracking::Pipeline& g_pipe;
extern Settings g_settings;
extern ReplayState g_replay;

void app_replay_start(const char* name);
void app_replay_stop();        // back to live, clears the pipeline
void app_reset_tracking();     // clear heading/segments/laps, keep settings
void app_settings_changed();   // apply + persist g_settings
void app_rec_start();          // REC: the calibration goes in the file's header
// Replaces the map with a saved layout (text) and saves it; live only.
void app_load_layout(const std::string& text);
// How long Pipeline::feed() takes per sample for a train (mean/max of the last second, us).
#include "feed_stats.h"
const tracking::FeedStats& app_feed_stats(int train);
