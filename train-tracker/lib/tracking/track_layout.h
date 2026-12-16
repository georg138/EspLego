#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include "track_graph.h"
#include "track_map.h"

namespace tracking {

// Every lap (route) found so far, combined into one layout. A route is
// placed onto the already placed ones through the longest run of curves they
// share (same direction, pieces, kink flag): the matched curves' start and
// end points give a best-fit rotation + shift. A route sharing nothing with
// them waits until one that links them turns up. On the figure 8, the upper
// loop and the switching lap share five curves, the lower loop and the
// switching lap both half circles, so after all three are driven they form
// one picture.
//
// Units cm/deg like TrackMap. The display frame is the first placed route's,
// turned so the whole layout's diameter lies along x.
class TrackLayout {
 public:
  struct Params {
    int max_routes = 6;
    int min_shared = 2;           // curves in a row two routes must share
    float min_span_cm = 30.0f;    // their points must spread this far (a pose, not a point)
    float max_fit_cm = 15.0f;     // rms misfit above this: not the same track
    // Merging: a later route's track within this of track already drawn, in
    // the same direction (+-merge_deg, either way round), is the same track.
    float merge_cm = 8.0f;
    float merge_deg = 25.0f;
    float merge_step_cm = 3.0f;
    // A lap read differently from every route but lying on one of them (a
    // curve misread, a straight a piece off) is that route, not a new one.
    float on_cm = 15.0f;
    float on_share = 0.95f;
    // the same loop read another way (a curve piece moved between curves)
    float rival_cm = 30.0f;
    float rival_share = 0.8f;
    // A route sharing no curves with the layout, placed by a guide (the loop
    // NewTrack drew for it by dead reckoning, 10-25 cm off): fitted to it
    // within guide_fit_cm rms, then snapped onto the straight route of the
    // switch it passes (within snap_cm / snap_deg) so the graph links it.
    float guide_fit_cm = 25.0f;
    float snap_cm = 30.0f, snap_deg = 25.0f;
  };
  struct GuidePt {
    float x, y, h;  // layout frame
  };
  // The merged layout, display frame: each piece of track once, branches
  // where a route leaves the others (at its switches).
  enum Kind : uint8_t { STRAIGHT, R40, R56, SWITCH, STUB };
  struct Line {
    float x0, y0, x1, y1;
    Kind kind;
  };
  struct Route {
    TrackMap map;
    std::string sig;   // curve sequence, canonical rotation
    bool placed = false;
    float c = 1, s = 0, tx = 0, ty = 0;  // route frame -> layout frame
    uint32_t stamp = 0;                  // when last found
    int seen = 1;                        // laps found as this route (also misread or reversed)
    std::vector<GuidePt> guide;          // where it was drawn (layout frame), if anywhere
    bool by_guide = false;               // placed by its guide (not by shared curves)
    // Laps lying on this route's track but read as another sequence (a
    // misread, or this route was the misread one): the latest such reading
    // and how many in a row read the same; kReplaceAfter of them replace
    // the route's map. Reset by a lap read as the route itself. Not saved.
    TrackMap alt;
    std::string alt_sig;
    int alt_n = 0;
  };
  static constexpr int kReplaceAfter = 3;

  void set_params(const Params& p) { p_ = p; }
  void clear();
  // A lap was (re)found and laid out as `m`: refresh the route with the
  // same sequence (its newer measurement replaces the map); the same route
  // driven the other way round or lying on a placed route's track (a
  // misread) only counts as seen, unless kReplaceAfter laps in a row read
  // it as the same other sequence: then that replaces it (a first lap read
  // wrong is corrected by the laps after it); else add it (in whichever direction
  // places it onto the layout) and place what can be placed. Full: an
  // unplaced route makes room (the oldest), placed ones never do (the
  // track graph is built from them).
  enum AddResult : uint8_t {
    REFRESHED,  // a known route (also the other way round, or misread)
    ADDED,      // a new route, placed onto the layout
    UNPLACED,   // a new route sharing too little with the layout to place it
    FULL,       // a new route, but max_routes routes all placed: not added
  };
  AddResult add(const TrackMap& m, uint32_t stamp);
  // Where route i lies, as drawn (a closed NewTrack loop): placed by it if
  // shared curves cannot. True if it is placed now.
  bool set_guide(int i, const std::vector<GuidePt>& pts);

  const std::vector<Route>& routes() const { return r_; }
  int placed_count() const;
  // The route with this map's sequence, -1 if none.
  int find(const TrackMap& m) const;
  // Point of the layout frame in the display frame.
  void layout_to_display(float x, float y, float hdg, float* dx, float* dy, float* dhdg) const;
  // ... and back.
  void display_to_layout(float dx, float dy, float* x, float* y) const;
  // Point of route r's map (its own frame) in the display frame.
  void to_display(int r, float x, float y, float hdg, float* dx, float* dy, float* dhdg) const;
  const std::vector<Line>& merged() const { return merged_; }
  // The layout as switches and runs between them (layout frame), and its
  // lines in the display frame: every piece once, switches with both routes,
  // stubs for switch ends never driven.
  const TrackGraph& graph() const { return graph_; }
  const std::vector<Line>& graph_lines() const { return graph_lines_; }
  float min_x() const { return min_x_; }
  float min_y() const { return min_y_; }
  float max_x() const { return max_x_; }
  float max_y() const { return max_y_; }

  static std::string signature(const TrackMap& m);

  // Text form: every route's map; placement, merge and graph are rebuilt on
  // load. load() replaces what is here; false (and empty) if unreadable.
  std::string save() const;
  bool load(const std::string& text);

 private:
  struct Key {
    int sign, pieces;
    bool kink;
    bool operator==(const Key& o) const { return sign == o.sign && pieces == o.pieces && kink == o.kink; }
  };
  static std::vector<int> curves(const TrackMap& m);  // curve element indices
  static Key key(const TrackMap::Elem& e);
  // m started where `old` (the same curves in a circle) starts, so the route's frame stays.
  static TrackMap in_phase(const TrackMap& m, const TrackMap& old);
  bool place(Route& b, const Route& a);  // b onto placed a
  bool place_by_guide(Route& b, const TrackGraph& g);
  void place_all();
  void update_frame();
  void merge();
  void rebuild();  // place, frame, merge, graph
  void set_map(int i, const TrackMap& m);  // a new reading of route i (keeps the frame)
  // Does placed b lie on route ri's track (on_share of its points within
  // on_cm, same direction)?
  bool lies_on(const Route& b, int ri) const { return lies_on(b, ri, p_.on_cm, p_.on_share); }
  bool lies_on(const Route& b, int ri, float on_cm, float share) const;
  // Is placed b route ri read another way: the same left/right curve pattern
  // (piece counts may differ) and its track near ri's (rival_cm, rival_share)?
  bool rival(const Route& b, int ri) const;
  static std::string turns(const TrackMap& m);  // "LRRL..", smallest rotation

  Params p_;
  std::vector<Route> r_;
  int ref_ = -1;          // the route whose frame is the layout frame
  float rot_ = 0;         // display rotation (rad)
  float min_x_ = 0, min_y_ = 0, max_x_ = 0, max_y_ = 0;
  std::vector<Line> merged_;
  TrackGraph graph_;
  std::vector<Line> graph_lines_;
};

}  // namespace tracking
