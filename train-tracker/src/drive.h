#pragma once
#include <cstdint>

#include "station_stop.h"
#include "trainlink.h"

// This train's speed through the knob controller, over ESP-NOW (same channel
// as the Wi-Fi the tracker is on). The controller is learned from its
// HubStatus broadcast. Speed for g_settings.drive_hub goes out at 5 Hz:
//  - MANUAL: the knob drives; nothing is asked (a knob that took over is
//    acknowledged this way).
//  - AUTO: the tracker drives at target(); the controller brakes the train
//    if these stop for 1.5 s.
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
void stop();             // AUTO, target 0, held there (no station program)
bool held();
// AUTO with a station (g_pipe.has_station()), not held: the target comes
// from the station program (cruise g_settings.cruise, stop, wait, go on).
bool station_program();
const tracking::StationStop& station();
// The knob took the train over (auto was dropped), for a while.
bool knob_took_over();

}  // namespace drive
