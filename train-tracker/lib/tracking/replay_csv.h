#pragma once
#include <cstdint>
#include <cstdio>
#include <functional>
#include <vector>

#include "fleet.h"
#include "pipeline.h"
#include "sample.h"

namespace tracking {

// Replays a recording (the SD log's CSV, see sdlog.cpp) through a Pipeline
// exactly as the device feeds it live. Lines:
//   <t_us>,gx,gy,gz,ax,ay,az   one IMU sample
//   #cal,<bias xyz>,<up xyz>    the gyro/accel calibration the run used
//   #drv,<t>,<known>,<pct>[,<level>]   the speed setting (sdlog::push_drive)
// Without "#cal" the run's last second (parked) stands in as the calibration:
// older runs start moving too soon to have a stationary second of their own.
// `each` runs after every sample. Returns false when the stream has no
// samples or never gets calibrated.
// A parsed recording, for callers that feed several trains from several files at once. Sample
// times are on the pipeline's clock (the log's start + 1.5 s).
struct CsvRun {
  struct Drv {
    int64_t t_us;
    bool known;
    int pct;
    float level;
  };
  std::vector<Sample> samples;
  std::vector<Drv> drv;
  float cal[6] = {};
  bool have_cal = false;
  // Train B (a second node's IMU, recorded into the same file): "#b,<the CSV columns>" lines
  // and a "#calb,..." line. Readers that do not know them skip them as comments.
  std::vector<Sample> samples_b;
  std::vector<Drv> drv_b;  // "#drvb,..." lines: its speed setting
  float cal_b[6] = {};
  bool have_cal_b = false;
};
bool read_csv(FILE* f, CsvRun* run);
bool read_csv_file(const char* path, CsvRun* run);
// The calibration (the "#cal" line, or the parked end of the run fed in front); false if the
// pipeline is not calibrated afterwards.
bool calibrate_for_replay(Pipeline& p, const CsvRun& run);
bool calibrate_b_for_replay(Pipeline& p, const CsvRun& run);  // the same for train B
// Applies the "#drv" events due by t_us; *di is the caller's cursor.
void apply_drive(Pipeline& p, const CsvRun& run, size_t* di, int64_t t_us);
void apply_drive_b(Pipeline& p, const CsvRun& run, size_t* di, int64_t t_us);

using ReplayStep = std::function<void(const Pipeline&, const Sample&)>;
bool replay_csv(Pipeline& p, FILE* f, const ReplayStep& each = nullptr);
bool replay_csv_file(Pipeline& p, const char* path, const ReplayStep& each = nullptr);

}  // namespace tracking

namespace tracking {

// A recording replayed through a Fleet: train A's samples and train B's "#b" ones merged by
// time. A run without B lines is just train A. Needs train A's calibration (see above); train
// B is calibrated the same way when it has samples.
using FleetStep = std::function<void(const Fleet&, int train, const Sample&)>;
bool replay_csv_fleet(Fleet& f, FILE* file, const FleetStep& each = nullptr);
bool replay_csv_fleet_file(Fleet& f, const char* path, const FleetStep& each = nullptr);

}  // namespace tracking
