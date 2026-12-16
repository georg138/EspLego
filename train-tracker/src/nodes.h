#pragma once
#include <cstddef>
#include <cstdint>

#include "sample.h"

// Train B: a StickS3 node (src/node/) riding the second train streams its raw IMU over
// ESP-NOW; this turns the packets into samples for the Fleet's train 1 and keeps the node's
// status. ESP-NOW is started by drive::begin() (it owns the init and the receive callback,
// which hands node packets to on_packet()). Also sends the 1 Hz beacon the nodes pair with.
//   Only node 1 is used (train B); other node ids are counted and ignored.
//   The first sender of node 1 is remembered; another MAC is taken only after 30 s of silence.
namespace nodes {

void begin();   // after esp_now_init()
void loop();    // main loop: the beacon
// Wi-Fi task: a received frame. True when it was a node packet (consumed).
bool on_packet(const uint8_t* mac, const uint8_t* data, int len);

bool pop(tracking::Sample& s);  // train B's next sample (main loop)
bool online();                  // IMU packets in the last 2 s
bool streaming();               // ... in the last 0.5 s: its train's place is current

struct Info {
  bool online = false;
  bool seen = false;           // ever heard since boot
  uint32_t packets = 0, duplicates = 0, recovered = 0, lost = 0, resyncs = 0;
  uint32_t pps = 0;            // packets per second now
  uint32_t ring_dropped = 0;   // samples lost between the radio and the main loop
  // from the node's 1 Hz NodeStatus
  bool status = false;
  int battery_mv = 0;
  bool charging = false;
  uint32_t rate_hz = 0, node_dropped = 0, node_overflow = 0;
  uint32_t boot = 0;
  uint8_t mac[6] = {};
};
Info info();

// The node restarted (its stream began again): reset train B. True once per restart.
bool take_restart();
// The node's stillness calibration (gyro bias dps, unit up vector), once per node boot.
bool take_cal(float bias[3], float up[3]);

}  // namespace nodes
