#pragma once
#include "fleet.h"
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
  // Train B's hub (the node on the second train); the same as train A's: none.
  int drive_hub_b = 3;
  int cruise = 30;
  int cruise_b = 30;
  int hub(int t) const { return t == 0 ? drive_hub : drive_hub_b; }
  int& hub(int t) { return t == 0 ? drive_hub : drive_hub_b; }
  int cruise_of(int t) const { return t == 0 ? cruise : cruise_b; }
  int& cruise_of(int t) { return t == 0 ? cruise : cruise_b; }
  // How far each train reaches from its sensor (cm), for the crossings.
  int nose_cm[2] = {15, 15};
  int tail_cm[2] = {15, 15};
  // AUTO stops (AUTO screen): at the station (set on MAP), before switches
  // entered at the points end (split) / at an exit (trail); waits, and how
  // far before a switch.
  bool auto_station = true;
  bool auto_split = false;
  bool auto_trail = false;
  int wait_station_s = 10;
  int wait_switch_s = 5;
  int stop_gap_cm = 10;
  tracking::StopRules stop_rules() const;

  void load();
  void save() const;
  void apply(tracking::Pipeline& p) const;
  void apply(tracking::Fleet& f) const;  // every train
};
