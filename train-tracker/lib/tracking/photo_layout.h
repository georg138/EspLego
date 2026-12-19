#pragma once
#include <string>
#include <vector>

#include "piece_fit.h"
#include "track_layout.h"

namespace tracking {

// The loops fitted to a photo (piece_fit) as a layout: the text the device
// loads (Pipeline::load_layout), frozen. The first loop's frame is the
// layout's; the others are placed onto it by the curves they share or, where
// they share none, by where they lie in the photo (their guide points). No
// gyro line: the device keeps the gyro scale it learned. "photo 1" marks where it came
// from (Pipeline::from_photo) until a train has driven on it.
struct PhotoLayout {
  bool ok = false;
  std::string text;
  std::string why;  // when !ok
  int routes = 0;
  int switches = 0;
};
PhotoLayout photo_layout(const std::vector<FitResult>& loops,
                         const TrackLayout::Params& lp = TrackLayout::Params());

}  // namespace tracking
