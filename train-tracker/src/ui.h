#pragma once

// Four touch screens (Live / Segments / Lap / Rec) drawn into a PSRAM sprite
// and pushed in one go, so nothing flickers. Call update() every loop.
namespace ui {

void begin();
void update();
void show_error(const char* msg);   // fatal init problems (no IMU, ...)

}  // namespace ui
