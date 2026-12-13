#include "replay_csv.h"

#include <cstring>

namespace tracking {

namespace {
constexpr int64_t kLeadUs = 1500000;  // the log starts 1.5 s into the pipeline's clock
}  // namespace

bool read_csv(FILE* f, CsvRun* run) {
  *run = CsvRun();
  char line[256];
  while (fgets(line, sizeof line, f)) {
    long long dt_us = 0;
    int known = 0, pct = 0;
    if (strncmp(line, "#drv,", 5) == 0) {
      float level = -1;
      if (sscanf(line + 5, "%lld,%d,%d,%f", &dt_us, &known, &pct, &level) >= 3)
        run->drv.push_back({dt_us + kLeadUs, known != 0, pct, level});
      continue;
    }
    if (strncmp(line, "#cal,", 5) == 0) {
      run->have_cal = sscanf(line + 5, "%f,%f,%f,%f,%f,%f", &run->cal[0], &run->cal[1],
                             &run->cal[2], &run->cal[3], &run->cal[4], &run->cal[5]) == 6;
      continue;
    }
    Sample s;
    long long t;
    if (sscanf(line, "%lld,%f,%f,%f,%f,%f,%f", &t, &s.gx, &s.gy, &s.gz, &s.ax, &s.ay, &s.az) != 7)
      continue;
    s.t_us = t + kLeadUs;
    run->samples.push_back(s);
  }
  return !run->samples.empty();
}

bool read_csv_file(const char* path, CsvRun* run) {
  FILE* f = fopen(path, "r");
  if (!f) return false;
  const bool ok = read_csv(f, run);
  fclose(f);
  return ok;
}

bool calibrate_for_replay(Pipeline& p, const CsvRun& run) {
  const auto& all = run.samples;
  if (all.empty()) return false;
  if (run.have_cal) {
    p.yaw.set_calibration(run.cal, run.cal + 3);
  } else {
    Sample m{};
    int n = 0;
    for (const auto& s : all)
      if (s.t_us > all.back().t_us - 1000000) {
        m.gx += s.gx; m.gy += s.gy; m.gz += s.gz;
        m.ax += s.ax; m.ay += s.ay; m.az += s.az;
        ++n;
      }
    m.gx /= n; m.gy /= n; m.gz /= n; m.ax /= n; m.ay /= n; m.az /= n;
    for (int64_t t = 0; t < kLeadUs; t += 5000) {
      Sample s = m;
      s.t_us = t;
      p.feed(s);
    }
  }
  return p.yaw.calibrated();
}

void apply_drive(Pipeline& p, const CsvRun& run, size_t* di, int64_t t_us) {
  for (; *di < run.drv.size() && run.drv[*di].t_us <= t_us; ++*di)
    p.set_drive(run.drv[*di].known, run.drv[*di].pct, run.drv[*di].level);
}

bool replay_csv(Pipeline& p, FILE* f, const ReplayStep& each) {
  CsvRun run;
  if (!read_csv(f, &run) || !calibrate_for_replay(p, run)) return false;
  size_t di = 0;
  for (const auto& s : run.samples) {
    apply_drive(p, run, &di, s.t_us);
    p.feed(s);
    if (each) each(p, s);
  }
  return true;
}

bool replay_csv_file(Pipeline& p, const char* path, const ReplayStep& each) {
  FILE* f = fopen(path, "r");
  if (!f) return false;
  const bool ok = replay_csv(p, f, each);
  fclose(f);
  return ok;
}

}  // namespace tracking
