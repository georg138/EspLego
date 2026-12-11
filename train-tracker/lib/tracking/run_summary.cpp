#include "run_summary.h"

#include <cstdio>

namespace tracking {

void collect_curves(const Pipeline& p, uint32_t* seen, std::vector<Segment>* out) {
  const auto& segs = p.segments();
  for (uint32_t k = p.segment_count() - *seen; k > 0; k--) {
    const Segment& g = segs[segs.size() - k];
    if (g.type != SegType::STRAIGHT) out->push_back(g);
  }
  *seen = p.segment_count();
}

std::string run_summary(const std::vector<Segment>& curves, const Pipeline& p) {
  std::string s;
  char b[96];
  for (const auto& g : curves) {
    snprintf(b, sizeof b, "%c %d %.0f %s%s\n", g.type == SegType::CURVE_L ? 'L' : 'R', g.pieces,
             double(g.angle_rounded), g.radius == Radius::R56 ? "R56" : "R40", g.kink ? " kink" : "");
    s += b;
  }
  s += "---\n";
  s += p.save_layout();
  return s;
}

}  // namespace tracking
