#pragma once
#include <cstdint>
#include <string>

#include "run_trains.h"
#include "stop_program.h"
#include "trainlink.h"

// The trains' speeds through the knob controller, over ESP-NOW (same channel
// as the Wi-Fi the tracker is on). The controller is learned from its
// HubStatus broadcast. Speed for each train's hub (g_settings.hub(t)) goes out
// at 5 Hz:
//  - MANUAL: the knob drives; nothing is asked (a knob that took over is
//    acknowledged this way).
//  - AUTO: the tracker drives at target() (a request, like a knob); the
//    controller brakes the train if these stop for 1.5 s. When the controller
//    reports the hub's min/max (and battery), the tracker maps the request
//    onto them and scales for the battery itself and sends the motor power
//    (POWER mode); the controller applies it as is.
// Train 0 (A) is the one this CoreS3 rides, train 1 (B) the node's. With both
// set to the same hub, B has none. `t` is the train everywhere, A by default.
// Needs include/secrets.h (Wi-Fi); otherwise enabled() is false.
namespace drive {

bool enabled();
void begin();  // after net::begin()
void loop();

bool linked();  // a HubStatus from the controller in the last 2 s
bool hub_ok(int t = 0);  // linked, and the train's hub is connected
// The train's hub as the controller reports it (valid while linked()).
const trainlink::HubState& hub(int t = 0);

void set_auto(bool on, int t = 0);  // on: continues from the current speed
bool is_auto(int t = 0);
void set_target(int v, int t = 0);  // -100..100, switches to AUTO
int target(int t = 0);
void stop(int t = 0);             // AUTO, target 0, held there (no stop program)
bool held(int t = 0);
// AUTO, not held, with stops to make (g_settings.stop_rules(): the station if
// one is set, before switches): the target comes from the stop program
// (cruise g_settings.cruise, stop, wait, go on).
bool program(int t = 0);
const tracking::StopProgram& stops(int t = 0);
// The knob took the train over (auto was dropped), for a while.
bool knob_took_over(int t = 0);

// The speed model (g_pipe.speed, saved per hub): learned from every curve
// driven at a steady setting (by the voltage at the motor: power x battery).
// CAL drives AUTO at motor powers 10/40/70/100 % of the way from min to max
// (raw, not battery-scaled; 25, 40, 55, 70 % requests with an old
// controller), stops paused, each until 2 curves were learned at it, then
// cruises on.
void start_cal(int t = 0);
void stop_cal(int t = 0);
bool cal_active(int t = 0);
int cal_pct(int t = 0);  // CAL's motor power (POWER) or request now
// POWER mode (the hub's min/max known): the motor power now.
bool power_mode(int t = 0);
int power(int t = 0);
// The hub's motor min/max (% of the full battery): set from here (sent to the
// controller, saved there), shown as asked until the controller confirms.
void set_limits(int min_power, int max_power, int t = 0);
int limit_min(int t = 0);
int limit_max(int t = 0);
int cal_step(int t = 0);
int cal_steps();
int cal_done_here(int t = 0);
int cal_curves();
void forget_model(int t = 0);

// --- both trains together, taking turns at the crossings (lib/coord) ---
// While pair_active() the trains are in AUTO and stop where the crossing rule
// says; train A's station stop works, the timed switch stops do not. STOP (either
// train's) stops both. A knob that takes a train over keeps it until AUTO is pressed
// for that train; the other one waits before the crossing.
bool pair_start(bool virtual_b);  // put train A just before its switch first
void pair_go();       // the next step, or on after a stop; after a fault: from the start
void pair_stop();     // both stand
void pair_end();      // over: both stand, held
bool pair_active();
const coord::RunTrains& pair();
std::string pair_text();  // what is going on / what to do (also why it did not start)

}  // namespace drive
