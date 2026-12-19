#pragma once
#include <string>

#include "photo.h"

// The web UI's side of read_track: its corrections in, the result out (JSON).
namespace photo {

// {"track":[[x,y],..], "floor":[[x,y],..]  clicked colour samples (photo px)
//  "brush":[[x,y,r,v],..]                   painted circles: v 1 = track, 2 = floor
//  "flip":[[x,y],..]                        clicks near a switch: its points the next way
//  "width_cm":6.4, "focal":0.8}             (optional) - all keys optional; "" = no hints.
// False (and *err) when it is not such JSON.
bool parse_hints(const std::string& json, int w, int h, Hints* out, std::string* err);

// {"ok","why","w","h","width_px","cm_per_px","tilt_deg",
//  "mask":[n0,n1,n0,..]   the track mask, row by row, as run lengths (floor first),
//  "lines":[[x,y,x,y,..],..]  centre lines (photo px),
//  "switches":[{"x","y","px","py"}]  forks and points ends (photo px),
//  "loops":[{"ok","why","pieces","rms","closure","track":[[x,y,kind],..]}]
//      the fitted pieces laid back onto the photo every ~2 cm; kind 0 straight, 1 R40,
//      2 R56, 3 switch,
//  "routes","switch_count","layout" (the text to save), "geometry" (as /api/geometry)}
std::string result_json(const Result& r);

}  // namespace photo
