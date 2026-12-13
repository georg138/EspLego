#pragma once

// Flash over Wi-Fi: called from a button long-press. Stops streaming, joins the AP from
// secrets.h and serves ArduinoOTA as esplego-node-<mac4>.local until an upload reboots the
// board, button A is pressed or 5 minutes pass (then it restarts). Blocks; returns only when
// there are no Wi-Fi credentials in secrets.h (the screen says so).
namespace ota {

void hostname(char* out, unsigned n);  // esplego-node-<last two MAC bytes>
void run();

}  // namespace ota
