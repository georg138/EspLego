#pragma once
#include <cstddef>
#include <cstdint>

// The node's ESP-NOW link to the CoreS3. The node stays a Wi-Fi station that is NOT
// associated (it only needs the AP's channel; ESP-NOW is on whatever channel the radio is on):
//  - the channel: a directed scan for the AP's SSID (it may be hidden) when secrets.h has the
//    Wi-Fi credentials, else (or when the AP is not found) hopping channels 1..13 until the
//    CoreS3's Beacon is heard; the last one is kept in NVS;
//  - the CoreS3's MAC: COORD_MAC from secrets.h, else the sender of the first Beacon (kept in
//    NVS; hold button A while powering up to forget it).
// Power save is off (it drops ESP-NOW frames).
namespace radio {

void begin();
void loop(uint32_t now_ms);
void forget_pairing();
bool paired();     // the CoreS3's MAC is known
bool linked();     // a Beacon from it in the last 4 s
uint8_t channel();
const uint8_t* coordinator();
// Unicast to the CoreS3 (false when not paired or the stack refused). The delivery result
// comes later: sent_ok()/sent_fail() count it.
bool send(const uint8_t* data, size_t len);
uint32_t sent_ok();
uint32_t sent_fail();
void stop();  // before OTA: ESP-NOW off

}  // namespace radio
