#pragma once
// What the node takes from include/secrets.h (gitignored, copy of secrets.h.example). Every
// define is optional: without Wi-Fi credentials the node finds the CoreS3's channel by
// listening for its beacon and OTA is off; without COORD_MAC it pairs with the first beacon.
#if __has_include("secrets.h")
#include "secrets.h"
#endif

#if defined(WIFI_SSID) && defined(WIFI_PASSWORD)
#define NODE_HAS_WIFI 1
#else
#define NODE_HAS_WIFI 0
#endif

#ifndef NODE_ID
#define NODE_ID 1  // 1..trainlink::kMaxNodes; node 1 is train B on the CoreS3
#endif
