#pragma once
#include <string>

#include "pipeline.h"

namespace tracking {

// Several trains on ONE track: each has its own Pipeline (IMU stream, heading, segments, laps,
// locator), all on a single shared TrackLayout. A lap found by any train adds to the layout
// and every other train's locator is pointed at the new graph, so a loop one train has driven
// is known to the others at once.
//
// Train 0 is the one the CoreS3 rides (AUTO, stations, the saved layout's header all belong to
// it); the layout text is its Pipeline's plus a "gyro2 <scale> <laps>" line for train 1's gyro
// scale. Like Pipeline, a Fleet is used from one thread only.
class Fleet {
 public:
  static constexpr int kTrains = 2;

  Fleet() : a_(layout_), b_(layout_) {}
  Fleet(const Fleet&) = delete;
  Fleet& operator=(const Fleet&) = delete;

  Pipeline& train(int i) { return i == 0 ? a_ : b_; }
  const Pipeline& train(int i) const { return i == 0 ? a_ : b_; }
  const TrackLayout& layout() const { return layout_; }

  // One IMU sample of train i; the others relink when this one changed the layout.
  void feed(int i, const Sample& s);
  // Forget the map (and every train's results): the CoreS3's RESET.
  void reset();
  // One train's restart (its node rebooted): its results go, the shared layout stays.
  void reset_train(int i);
  void clear_map();  // map only, keeps the gyro calibrations
  void set_frozen(bool f);
  bool frozen() const { return a_.frozen(); }

  // Train 0's layout text plus train 1's gyro scale; old texts (no gyro2 line) load.
  std::string save_layout() const;
  bool load_layout(const std::string& text);
  // Changes whenever the layout or a train's saved state does (save it then).
  uint32_t layout_version() const { return a_.layout_version() + b_.layout_version(); }

 private:
  void relink_others(int from);
  TrackLayout layout_;  // before the pipelines
  Pipeline a_, b_;
};

}  // namespace tracking
