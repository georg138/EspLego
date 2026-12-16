#pragma once
#include <vector>

namespace tracking {

// A closed way round the track graph, in one direction of travel, using each
// run and switch route at most once: what a train drives whose switches are
// never thrown. Positions on it are cm from the start of its first step.
struct LoopPath {
  struct Step {
    int seg = 0, dir = 1;   // GraphLocator's segment, driven this way
    int run = -1, sw = -1;  // what it is: a run, or a route through switch sw
    float at = 0, len = 0;  // where it starts on the loop, its length
    int in = -1, out = -1;  // nodes (switch * 3 + port) it is entered / left at
  };
  std::vector<Step> steps;
  float len = 0;

  bool valid() const { return !steps.empty() && len > 0; }
  // The step on segment seg driven along dir (0: either way), or -1.
  int find(int seg, int dir = 0) const {
    for (int i = 0; i < int(steps.size()); i++)
      if (steps[i].seg == seg && (dir == 0 || steps[i].dir == dir)) return i;
    return -1;
  }
};

}  // namespace tracking
