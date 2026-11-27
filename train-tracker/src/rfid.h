#pragma once
#include <cstdint>

// M5Stack Unit RFID2 (WS1850S, MFRC522-compatible, I2C 0x28) on Port A.
// Polled every 20 ms in its own task (a tag is in the field for ~100 ms at
// 0.3 m/s). Port A is the ESP32's I2C0 (Arduino `Wire`); M5Unified's internal
// bus is I2C1, so no lock is shared with the IMU.
namespace rfid {

constexpr int kHistory = 8;

struct Read {
  char uid[24] = "";   // hex, e.g. "04A1B2C3D4E580"
  uint32_t ms = 0;     // millis() of the read
};

void begin();
bool present();             // unit answered at boot
uint32_t reads();           // tag passes (the same tag within 1 s counts once)
int distinct();             // different UIDs seen since boot (up to 32 tracked)
int history(Read* out);     // newest first, returns count (<= kHistory)

}  // namespace rfid
