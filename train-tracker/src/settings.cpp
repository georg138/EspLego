#include "settings.h"

#include <Preferences.h>

void Settings::load() {
  Preferences p;
  if (!p.begin("tracker", true)) return;
  enter_dps = p.getFloat("enter", enter_dps);
  exit_dps = p.getFloat("exit", exit_dps);
  min_dur_s = p.getFloat("mindur", min_dur_s);
  expected_kinks = p.getInt("kinks", expected_kinks);
  auto_lap = p.getBool("autolap", auto_lap);
  sleep_min = p.getInt("sleepmin", sleep_min);
  off_min = p.getInt("offmin", off_min);
  servo_min_us = p.getInt("svmin", servo_min_us);
  servo_max_us = p.getInt("svmax", servo_max_us);
  servo_a_deg = p.getInt("sva", servo_a_deg);
  servo_b_deg = p.getInt("svb", servo_b_deg);
  drive_hub = p.getInt("dhub", drive_hub);
  drive_hub_b = p.getInt("dhubb", drive_hub_b);
  cruise = p.getInt("cruise", cruise);
  cruise_b = p.getInt("cruiseb", cruise_b);
  nose_cm[0] = p.getInt("nosea", nose_cm[0]);
  nose_cm[1] = p.getInt("noseb", nose_cm[1]);
  tail_cm[0] = p.getInt("taila", tail_cm[0]);
  tail_cm[1] = p.getInt("tailb", tail_cm[1]);
  auto_station = p.getBool("astn", auto_station);
  auto_split = p.getBool("asplit", auto_split);
  auto_trail = p.getBool("atrail", auto_trail);
  wait_station_s = p.getInt("wstn", wait_station_s);
  wait_switch_s = p.getInt("wsw", wait_switch_s);
  stop_gap_cm = p.getInt("gap", stop_gap_cm);
  p.end();
}

void Settings::save() const {
  Preferences p;
  if (!p.begin("tracker", false)) return;
  p.putFloat("enter", enter_dps);
  p.putFloat("exit", exit_dps);
  p.putFloat("mindur", min_dur_s);
  p.putInt("kinks", expected_kinks);
  p.putBool("autolap", auto_lap);
  p.putInt("sleepmin", sleep_min);
  p.putInt("offmin", off_min);
  p.putInt("svmin", servo_min_us);
  p.putInt("svmax", servo_max_us);
  p.putInt("sva", servo_a_deg);
  p.putInt("svb", servo_b_deg);
  p.putInt("dhub", drive_hub);
  p.putInt("dhubb", drive_hub_b);
  p.putInt("cruise", cruise);
  p.putInt("cruiseb", cruise_b);
  p.putInt("nosea", nose_cm[0]);
  p.putInt("noseb", nose_cm[1]);
  p.putInt("taila", tail_cm[0]);
  p.putInt("tailb", tail_cm[1]);
  p.putBool("astn", auto_station);
  p.putBool("asplit", auto_split);
  p.putBool("atrail", auto_trail);
  p.putInt("wstn", wait_station_s);
  p.putInt("wsw", wait_switch_s);
  p.putInt("gap", stop_gap_cm);
  p.end();
}

tracking::StopRules Settings::stop_rules() const {
  tracking::StopRules r;
  r.station = auto_station;
  r.split = auto_split;
  r.trail = auto_trail;
  r.gap_cm = float(stop_gap_cm);
  r.wait_station_s = float(wait_station_s);
  r.wait_switch_s = float(wait_switch_s);
  return r;
}

void Settings::apply(tracking::Pipeline& p) const {
  auto sp = p.seg.params();
  sp.curve_enter_dps = enter_dps;
  sp.curve_exit_dps = exit_dps;
  sp.min_curve_s = min_dur_s;
  p.seg.set_params(sp);
  p.laps.set_expected_kinks(expected_kinks);
  p.laps.set_mode(auto_lap ? tracking::LapStats::Mode::AUTO : tracking::LapStats::Mode::MANUAL);
}

void Settings::apply(tracking::Fleet& f) const {
  for (int i = 0; i < tracking::Fleet::kTrains; i++) apply(f.train(i));
}
