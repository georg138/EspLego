#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include "pipeline.h"

namespace tracking {

// Appends the curves found since `*seen` segments ago (segments() only keeps
// the most recent ones, so call after every sample); straights are skipped.
void collect_curves(const Pipeline& p, uint32_t* seen, std::vector<Segment>* out);

// A stable text form of a replayed run: one line per curve, then "---" and
// the saved layout. For comparing replays across builds (golden files).
std::string run_summary(const std::vector<Segment>& curves, const Pipeline& p);

}  // namespace tracking
