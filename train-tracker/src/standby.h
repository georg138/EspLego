#pragma once
#include <cstdint>

// Auto sleep / power-off when the train stands still, counted from the last
// activity (moving, touch, recording, replay, OTA, charger attached):
//   Settings::sleep_min (2) -> deep sleep, a touch wakes it (= a normal boot)
//   Settings::off_min   (5) -> switched off; the power button turns it on
// The second stage is a deep-sleep timer: boot_check() sees the timer wake and
// powers off before anything else starts.
// Names: sleep() and link() are POSIX functions, hence "standby".
namespace standby {

void boot_check();         // first thing in setup()
void loop();               // main loop, after M5.update()
int seconds_to_sleep();    // -1 unless the countdown (last 30 s) is running

}  // namespace standby
