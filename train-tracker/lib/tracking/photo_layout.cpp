#include "photo_layout.h"

#include <cstdio>

namespace tracking {

PhotoLayout photo_layout(const std::vector<FitResult>& loops, const TrackLayout::Params& lp) {
  PhotoLayout out;
  if (loops.empty()) {
    out.why = "no loops";
    return out;
  }
  TrackLayout L;
  L.set_params(lp);
  const float ox = loops[0].start_x, oy = loops[0].start_y;  // the layout frame's origin
  for (size_t i = 0; i < loops.size(); i++) {
    const FitResult& f = loops[i];
    char b[96];
    if (!f.ok) {
      snprintf(b, sizeof b, "loop %d: %s", int(i) + 1, f.why.c_str());
      out.why = b;
      return out;
    }
    const auto r = L.add(f.map, uint32_t(i + 1));
    if (r == TrackLayout::FULL) {
      snprintf(b, sizeof b, "more than %d loops", lp.max_routes);
      out.why = b;
      return out;
    }
    if (r == TrackLayout::REFRESHED) continue;  // the same loop again (or the other way round)
    const int at = L.find(f.map);
    if (at < 0) continue;
    std::vector<TrackLayout::GuidePt> g(f.guide);
    for (auto& p : g) p.x -= ox, p.y -= oy;
    L.set_guide(at, g);
  }
  for (size_t i = 0; i < L.routes().size(); i++)
    if (!L.routes()[i].placed) {
      char b[96];
      snprintf(b, sizeof b, "loop %d could not be placed onto the others", int(i) + 1);
      out.why = b;
      return out;
    }
  out.routes = int(L.routes().size());
  out.switches = int(L.graph().switches().size());
  out.text = "frozen 1\n" + L.save();
  out.ok = true;
  return out;
}

}  // namespace tracking
