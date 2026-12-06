#pragma once
#include <cstdint>

// Knobs (quadrature in interrupts, buttons polled), the extra buttons, LEDs,
// the battery ADC and deep sleep.
namespace io {

void begin();
// Detents turned since the last call (+ clockwise).
int take_steps(int knob);
bool knob_pressed(int knob);
bool couple_pressed();
bool stop_pressed();
void leds(bool green, bool red, const bool hub[4]);
// Battery volts (median of 5 readings, one every 10 s); < 0 until the first.
float battery_v();
void loop(uint32_t now_ms);
[[noreturn]] void deep_sleep();

}  // namespace io
