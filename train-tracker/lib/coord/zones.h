#pragma once
#include <vector>

#include "loop_path.h"

// Where several trains, each on its own loop, can meet: crossing zones.
namespace coord {

// One passage of a loop through a zone: from `in` to `out` (cm on the loop;
// out may be past the loop's length when the passage runs over its start).
struct ZonePass {
  int zone = 0;
  float in = 0, out = 0;
  int in_node = -1, out_node = -1;  // switch ends it enters / leaves at
};

struct ZoneMap {
  int zones = 0;
  // per loop, in driving order
  std::vector<std::vector<ZonePass>> pass;
  // the GraphLocator segments of each zone, to draw it
  std::vector<std::vector<int>> segs;
  // A loop without room for a whole train to wait clear of its zones (or
  // wholly shared with another), -1: none. Such loops cannot run together.
  int no_room = -1;
};

// The zones shared by these loops (one per train): every run and every
// switch used by more than one loop, joined where they follow each other on a
// loop. A switch counts as used whichever route is taken: its routes touch.
// Two zones with less than room_cm of a loop between them become one (a train
// waiting there would stand in the first).
ZoneMap find_zones(const std::vector<tracking::LoopPath>& loops, float room_cm);

}  // namespace coord
