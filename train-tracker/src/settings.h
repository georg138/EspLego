#pragma once
#include "pipeline.h"

// Tunables edited on the Rec screen, kept in NVS so they survive a reboot.
struct Settings {
  float enter_dps = 12.0f;   // matches tracking::Segmenter::Params defaults
  float exit_dps = 6.0f;
  float min_dur_s = 0.25f;
  int expected_kinks = 0;
  bool auto_lap = false;
  // Auto standby (src/standby): deep sleep / power off after this many idle
  // minutes; 0 = never. Not on the UI.
  int sleep_min = 2;
  int off_min = 5;

  void load();
  void save() const;
  void apply(tracking::Pipeline& p) const;
};
