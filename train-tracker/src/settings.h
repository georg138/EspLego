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
  // Servo test (src/servo, TEST screen): pulse range for 0..180 deg and the
  // two switch positions.
  int servo_min_us = 500;
  int servo_max_us = 2500;
  int servo_a_deg = 60;
  int servo_b_deg = 120;
  // Driving through the knob controller (src/drive, MAP): this train's hub
  // (1..5) and the AUTO cruise speed.
  int drive_hub = 2;
  int cruise = 30;

  void load();
  void save() const;
  void apply(tracking::Pipeline& p) const;
};
