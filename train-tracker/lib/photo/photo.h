#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include "photo_layout.h"
#include "piece_fit.h"

// The track map from one photo of the layout, taken roughly from above:
//  1. track or floor per pixel (colour groups; the user's clicked samples decide when given),
//  2. the track's centre line (thinning) and width (distance to its edge),
//  3. the tilt and scale from that width (the track is the same width everywhere),
//  4. switches (where the centre line forks) and which way their points face,
//  5. every drivable loop (into a switch at its points: either branch; from a branch: on to
//     the points), in cm,
//  6. LEGO pieces fitted to them (tracking::fit_loops) and the layout (tracking::photo_layout).
namespace photo {

struct Image {
  int w = 0, h = 0;
  std::vector<uint8_t> rgba;  // w * h * 4, rows top to bottom
};

struct Px {
  int x, y;
};

struct Hints {
  std::vector<Px> track;       // "this is track" clicks
  std::vector<Px> floor;       // "this is floor" clicks
  std::vector<uint8_t> paint;  // empty or w * h: 1 = track, 2 = floor (the brush), 0 = as found
  std::vector<Px> flip;        // a click near a switch: its points face the next way round
  float track_width_cm = 6.4f; // what the width in the photo is compared with (8 studs)
  float focal = 0.8f;          // the camera's focal length over the photo's longer side
                               // (phone main cameras: ~0.75-0.85), for a tilted photo
};

struct Switch {
  float x, y;              // where the centre line forks (px)
  float px, py;            // its points end (px)
  int edges[3];            // the edges meeting there; edges[0] leads to the points
  int diverging = -1;      // edges[1] or edges[2]: the branch turning away from the points' line
};

struct Edge {
  int a = -1, b = -1;              // switches at its ends (-1: none, a dead end or a closed loop)
  bool closed = false;             // a loop with no switch on it
  std::vector<float> x, y;         // centre line (px), from a to b
};

struct Result {
  bool ok = false;
  std::string why;                 // when !ok, or a warning
  int w = 0, h = 0;
  std::vector<uint8_t> mask;       // w * h: 1 = track
  float width_px = 0;              // the track's width in the photo (median)
  // photo px -> cm (a camera tilted against the floor): p = (x - cx, y - cy), q = p / d with
  // d = 1 + g p.x + hh p.y, then q stretched by `stretch` along (g, hh); X = k q.x, Y = -k q.y
  float k = 0, g = 0, hh = 0, cx = 0, cy = 0, stretch = 1;
  std::vector<Edge> edges;
  std::vector<Switch> switches;
  std::vector<std::vector<int>> loops;  // drivable loops: e + 1 = edge e driven a -> b, -(e + 1) b -> a
  std::vector<std::vector<tracking::FitPt>> loops_cm;
  std::vector<tracking::FitPt> points_cm;  // the switches' points ends
  std::vector<tracking::FitResult> fits;
  tracking::PhotoLayout layout;

  void to_cm(float x, float y, float* X, float* Y) const;
  void to_px(float X, float Y, float* x, float* y) const;
};

Result read_track(const Image& img, const Hints& hints = Hints(),
                  const tracking::FitParams& fp = tracking::FitParams());

}  // namespace photo
