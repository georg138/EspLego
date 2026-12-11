#pragma once
#include <string>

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

extern tracking::Pipeline g_pipe;
extern Settings g_settings;
extern ReplayState g_replay;

void app_replay_start(const char* name);
void app_replay_stop();        // back to live, clears the pipeline
void app_reset_tracking();     // clear heading/segments/laps, keep settings
void app_settings_changed();   // apply + persist g_settings
void app_rec_start();          // REC: the calibration goes in the file's header
// Replaces the map with a saved layout (text) and saves it; live only.
void app_load_layout(const std::string& text);
