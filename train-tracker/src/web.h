#pragma once

// Recordings over Wi-Fi: a small HTTP server (port 80) in its own task.
//   GET  /                 file list (HTML) with download / delete
//   GET  /list.txt         "name size" per line (for scripts)
//   GET  /run_NNN.csv      download one recording
//   POST /delete?f=NAME    delete one recording
// Started by net once Wi-Fi is up. SD reads hold sdlog::bus_lock() only per
// 4 KB chunk, so the screen keeps running during a download.
namespace web {

void begin();   // idempotent; call once connected
bool busy();    // a request ran in the last 10 s (keeps standby awake)

}  // namespace web
