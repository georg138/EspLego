#pragma once
#include <cstdint>

// Battery monitor (AXP2101 fuel gauge via M5Unified). update() polls every 2 s
// from the main loop under the internal-I2C lock shared with the IMU task.
namespace power {

void update();
bool known();         // false until the first read
int level();          // 0..100 %
int millivolts();
bool charging();
bool usb();            // external 5 V present (charging or already full)
bool low();           // <= 15 % and not charging

}  // namespace power
