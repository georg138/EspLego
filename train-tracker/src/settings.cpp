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
  cruise = p.getInt("cruise", cruise);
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
  p.putInt("cruise", cruise);
  p.end();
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
