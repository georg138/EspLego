#pragma once
#include <cstdint>

// Wi-Fi + ArduinoOTA. Credentials come from include/secrets.h (gitignored, copy
// include/secrets.h.example); without that file the firmware builds with Wi-Fi
// and OTA disabled and can only be flashed over USB.
// Phase 4 adds the ESP-NOW report to the controller here (same channel as Wi-Fi).
namespace net {

enum class State : uint8_t { kOff, kConnecting, kReady };

void begin();
void loop();            // main loop; blocks while an OTA upload is running
State state();
const char* ip();       // "" until connected
const char* hostname();
bool ota_active();      // an upload is running

}  // namespace net
