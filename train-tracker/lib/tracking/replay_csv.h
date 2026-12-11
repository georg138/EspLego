#pragma once
#include <cstdint>
#include <cstdio>
#include <functional>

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
using ReplayStep = std::function<void(const Pipeline&, const Sample&)>;
bool replay_csv(Pipeline& p, FILE* f, const ReplayStep& each = nullptr);
bool replay_csv_file(Pipeline& p, const char* path, const ReplayStep& each = nullptr);

}  // namespace tracking
