#pragma once
#include <cstdint>

#include "stop_program.h"
#include "trainlink.h"

// This train's speed through the knob controller, over ESP-NOW (same channel
// as the Wi-Fi the tracker is on). The controller is learned from its
// HubStatus broadcast. Speed for g_settings.drive_hub goes out at 5 Hz:
//  - MANUAL: the knob drives; nothing is asked (a knob that took over is
//    acknowledged this way).
//  - AUTO: the tracker drives at target() (a request, like a knob); the
//    controller brakes the train if these stop for 1.5 s. When the controller
//    reports the hub's min/max (and battery), the tracker maps the request
//    onto them and scales for the battery itself and sends the motor power
//    (POWER mode); the controller applies it as is.
// Needs include/secrets.h (Wi-Fi); otherwise enabled() is false.
namespace drive {

bool enabled();
void begin();  // after net::begin()
void loop();

bool linked();  // a HubStatus from the controller in the last 2 s
// The train's hub as the controller reports it (valid while linked()).
const trainlink::HubState& hub();

void set_auto(bool on);  // on: continues from the current speed
bool is_auto();
void set_target(int v);  // -100..100, switches to AUTO
int target();
void stop();             // AUTO, target 0, held there (no stop program)
bool held();
// AUTO, not held, with stops to make (g_settings.stop_rules(): the station if
// one is set, before switches): the target comes from the stop program
// (cruise g_settings.cruise, stop, wait, go on).
bool program();
const tracking::StopProgram& stops();
// The knob took the train over (auto was dropped), for a while.
bool knob_took_over();

// The speed model (g_pipe.speed, saved per hub): learned from every curve
// driven at a steady setting (by the voltage at the motor: power x battery).
// CAL drives AUTO at motor powers 10/40/70/100 % of the way from min to max
// (raw, not battery-scaled; 25, 40, 55, 70 % requests with an old
// controller), stops paused, each until 2 curves were learned at it, then
// cruises on.
void start_cal();
void stop_cal();
bool cal_active();
int cal_pct();  // CAL's motor power (POWER) or request now
// POWER mode (the hub's min/max known): the motor power now.
bool power_mode();
int power();
// The hub's motor min/max (% of the full battery): set from here (sent to the
// controller, saved there), shown as asked until the controller confirms.
void set_limits(int min_power, int max_power);
int limit_min();
int limit_max();
int cal_step();
int cal_steps();
int cal_done_here();
int cal_curves();
void forget_model();

}  // namespace drive
