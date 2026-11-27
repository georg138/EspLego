#pragma once

// M5Stack Servo Kit 180 deg on Port B (signal on the port's "out" pin, via the
// kit's Grove-to-servo adapter). 50 Hz LEDC PWM; the pulse is switched off 1 s
// after the last move so the servo does not buzz or hold current.
namespace servo {

void begin();
void loop();                    // main loop: sweep steps, idle switch-off
void set_angle(float deg);      // 0..180, mapped onto Settings servo_min/max_us
void sweep();                   // 0 -> 180 -> 0, ~4 s
bool sweeping();
float angle();                  // last commanded angle
bool powered();                 // pulses currently being sent
int pin();                      // Port B GPIOs carrying the pulse (-1 = none)
int pin2();

}  // namespace servo
