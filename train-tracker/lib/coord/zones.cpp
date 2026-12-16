#include "zones.h"

#include <algorithm>
#include <map>
#include <set>

namespace coord {
namespace {
using tracking::LoopPath;

// a run or a whole switch: what one train can have at a time
int resource(const LoopPath::Step& s) { return s.sw >= 0 ? -1 - s.sw : s.run; }

struct Groups {  // union-find over resources
  std::map<int, int> up;
  int root(int a) {
    if (!up.count(a)) up[a] = a;
    while (up[a] != a) a = up[a];
    return a;
  }
  void join(int a, int b) { up[root(a)] = root(b); }
};
}  // namespace

ZoneMap find_zones(const std::vector<LoopPath>& loops, float room_cm) {
  ZoneMap z;
  z.pass.resize(loops.size());
  std::map<int, std::set<int>> users;
  for (int l = 0; l < int(loops.size()); l++)
    for (const auto& s : loops[l].steps) users[resource(s)].insert(l);
  std::set<int> in_zone;
  Groups g;
  for (const auto& u : users)
    if (u.second.size() > 1) in_zone.insert(u.first);

  // The stretches of loop l inside (or outside) the zones: step ranges,
  // cyclic, starting after a change. Empty when the whole loop is of one kind.
  struct Part {
    int from, n;
    bool zone;
    float len;
  };
  auto parts = [&](const LoopPath& L) {
    std::vector<Part> out;
    const int n = int(L.steps.size());
    auto zn = [&](int i) { return in_zone.count(resource(L.steps[(i + n) % n])) > 0; };
    int first = -1;
    for (int i = 0; i < n && first < 0; i++)
      if (zn(i) != zn(i - 1)) first = i;
    if (first < 0) return out;
    for (int k = 0; k < n; k++) {
      const int i = (first + k) % n;
      if (k == 0 || zn(i) != zn(i - 1)) out.push_back({i, 0, zn(i), 0.0f});
      ++out.back().n;
      out.back().len += L.steps[i].len;
    }
    return out;
  };

  // too little room between two zones: what lies between joins them
  for (bool changed = true; changed;) {
    changed = false;
    for (const auto& L : loops) {
      const auto ps = parts(L);
      int zones = 0;
      for (const auto& p : ps) zones += p.zone;
      if (zones < 2) continue;  // one zone only: no_room is checked below
      for (const auto& p : ps) {
        if (p.zone || p.len >= room_cm) continue;
        for (int k = 0; k < p.n; k++)
          in_zone.insert(resource(L.steps[(p.from + k) % L.steps.size()]));
        changed = true;
        break;
      }
      if (changed) break;
    }
  }
  for (const auto& L : loops) {
    const int n = int(L.steps.size());
    for (int i = 0; i < n; i++) {
      const int a = resource(L.steps[i]), b = resource(L.steps[(i + 1) % n]);
      if (in_zone.count(a) && in_zone.count(b)) g.join(a, b);
    }
  }
  std::map<int, int> num;  // root -> zone number
  auto zone_of = [&](int res) {
    const int r = g.root(res);
    if (!num.count(r)) num[r] = z.zones++;
    return num[r];
  };

  std::vector<std::set<int>> segs;
  for (int l = 0; l < int(loops.size()); l++) {
    const auto& L = loops[l];
    const auto ps = parts(L);
    const int n = int(L.steps.size());
    if (ps.empty() && n > 0 && in_zone.count(resource(L.steps[0]))) z.no_room = l;
    for (const auto& p : ps) {
      if (!p.zone) {
        if (p.len < room_cm) z.no_room = l;
        continue;
      }
      const auto& a = L.steps[p.from];
      ZonePass q;
      q.zone = zone_of(resource(a));
      q.in = a.at;
      q.out = a.at + p.len;
      q.in_node = a.in;
      q.out_node = L.steps[(p.from + p.n - 1) % n].out;
      z.pass[l].push_back(q);
    }
    for (const auto& s : L.steps) {
      if (!in_zone.count(resource(s))) continue;
      const int k = zone_of(resource(s));
      if (int(segs.size()) <= k) segs.resize(k + 1);
      segs[k].insert(s.seg);
    }
    std::sort(z.pass[l].begin(), z.pass[l].end(),
              [](const ZonePass& a, const ZonePass& b) { return a.in < b.in; });
  }
  segs.resize(z.zones);
  for (const auto& s : segs) z.segs.emplace_back(s.begin(), s.end());
  return z;
}

}  // namespace coord
