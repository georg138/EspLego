#pragma once
#include <cstddef>
#include <cstdint>

// NimBLE central for up to 5 LEGO hubs. Connecting runs in its own task (it
// blocks); everything the hubs send comes out of poll() in the main loop.
// Hub 1 and hub 5 are alternatives: whichever connects first parks the other.
namespace ble {

enum Kind : uint8_t { READY, DISCONNECTED, NOTIFY };
struct Event {
  uint8_t hub;  // 0..4
  Kind kind;
  uint8_t len;
  uint8_t data[40];
};

void begin(const char* const macs[5]);
bool poll(Event* e);
bool write(int hub, const uint8_t* data, size_t len);
int connected_count();
// For OTA: stop scanning and, after 0.5 s (time for the brake commands), drop
// every hub link, then (1.5 s) switch Bluetooth off, so Wi-Fi has the radio.
// Until the next reboot.
void pause();
// pause() finished: Bluetooth is off (1.5 s after pause()).
bool off();

}  // namespace ble
