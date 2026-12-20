#include "photo_layout.h"

#include <algorithm>
#include <cstdio>

namespace tracking {

PhotoLayout photo_layout(const std::vector<FitResult>& loops, const TrackLayout::Params& lp) {
  PhotoLayout out;
  if (loops.empty()) {
    out.why = "no loops";
    return out;
  }
  // the loops with the most switches first: the others are placed onto their switches
  std::vector<size_t> order(loops.size());
  for (size_t i = 0; i < order.size(); i++) order[i] = i;
  auto switches = [](const FitResult& f) {
    int n = 0;
    for (const auto& e : f.map.elems()) n += e.sw ? 1 : e.pair ? 2 : 0;
    return n;
  };
  std::stable_sort(order.begin(), order.end(),
                   [&](size_t a, size_t b) { return switches(loops[a]) > switches(loops[b]); });
  TrackLayout L;
  L.set_params(lp);
  const float ox = loops[order[0]].start_x, oy = loops[order[0]].start_y;  // the layout's origin
  for (size_t i : order) {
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
      snprintf(b, sizeof b, "loop %d could not be placed onto the others", int(order[i]) + 1);
      out.why = b;
      return out;
    }
  out.routes = int(L.routes().size());
  out.switches = int(L.graph().switches().size());
  out.text = "frozen 1\nphoto 1\n" + L.save();
  out.ok = true;
  return out;
}

}  // namespace tracking
