#pragma once
#include <string>

#include "api_cmd.h"

// The web UI's API (routes in web.cpp). The web server task runs on core 0 while g_pipe, g_settings and the drive state belong to
// the main loop, so the two never touch the same objects:
//  - state: the main loop publishes JSON snapshots under a mutex; the web
//    task serves a copy of them;
//  - commands: the web task queues parsed commands; the main loop runs them.
namespace api {

void begin();    // setup(): the queue and the mutex
void publish();  // main loop: refreshes the snapshots (5 Hz)
void drain();    // main loop: runs queued commands

// --- web task side ---
// The newest state / geometry JSON; false before the first publish.
bool state(std::string* out);
bool geometry(std::string* out);
// Queues a command (takes ownership); false (and deleted) when the queue is full.
bool submit(tracking::Command* c);

}  // namespace api
