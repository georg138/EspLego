#pragma once
#include <cstdint>

#include "trainlink.h"

// Wi-Fi and ESP-NOW. Normally the station is NOT associated: it only sits on
// the AP's channel (found by a scan for WIFI_SSID), where the CoreS3 (which is
// associated) sends from. Associated, Wi-Fi would have to use modem sleep
// next to BLE and miss ESP-NOW frames. OTA mode (Couple + Stop All held 3 s)
// joins the AP for ArduinoOTA.
namespace radio {

void begin();
void loop(uint32_t now_ms);
// A speed command from the coordinator.
bool poll(trainlink::Speed* s);
// Min/max for a hub's motor from the coordinator.
bool poll(trainlink::Limits* l);
void send_status(const trainlink::HubStatus& s);
uint8_t channel();  // 0 = not found yet
void start_ota();
bool ota_mode();
uint32_t rx_count();
// Speed frames the coordinator sent while we listened (rx_count/sent = delivery).
uint32_t sent_count();

}  // namespace radio
