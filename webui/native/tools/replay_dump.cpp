// Replays a recording through lib/tracking directly (no C ABI) and prints
// the curves found and the final layout: the reference the .NET tests (via
// P/Invoke) and the firmware's host tests are compared against.
//   replay_dump run_033.csv [layout.txt]
#include <cstdio>
#include <fstream>
#include <sstream>

#include "replay_csv.h"
#include "run_summary.h"

int main(int argc, char** argv) {
  if (argc < 2) return 2;
  tracking::Pipeline p;
  if (argc > 2) {
    std::ifstream f(argv[2]);
    std::stringstream ss;
    ss << f.rdbuf();
    if (!p.load_layout(ss.str())) return 3;
  }
  std::vector<tracking::Segment> curves;
  uint32_t seen = p.segment_count();
  if (!tracking::replay_csv_file(p, argv[1], [&](const tracking::Pipeline& q, const tracking::Sample&) {
        tracking::collect_curves(q, &seen, &curves);
      }))
    return 1;
  fputs(tracking::run_summary(curves, p).c_str(), stdout);
  return 0;
}
