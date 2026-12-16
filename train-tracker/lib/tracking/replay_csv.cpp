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
    if (strncmp(line, "#drvb,", 6) == 0) {
      float level = -1;
      if (sscanf(line + 6, "%lld,%d,%d,%f", &dt_us, &known, &pct, &level) >= 3)
        run->drv_b.push_back({dt_us + kLeadUs, known != 0, pct, level});
      continue;
    }
    if (strncmp(line, "#cal,", 5) == 0) {
      run->have_cal = sscanf(line + 5, "%f,%f,%f,%f,%f,%f", &run->cal[0], &run->cal[1],
                             &run->cal[2], &run->cal[3], &run->cal[4], &run->cal[5]) == 6;
      continue;
    }
    if (strncmp(line, "#calb,", 6) == 0) {
      run->have_cal_b = sscanf(line + 6, "%f,%f,%f,%f,%f,%f", &run->cal_b[0], &run->cal_b[1],
                               &run->cal_b[2], &run->cal_b[3], &run->cal_b[4],
                               &run->cal_b[5]) == 6;
      continue;
    }
    // train B's samples ride in the same file as "#b,<same columns>" lines
    const bool b = strncmp(line, "#b,", 3) == 0;
    Sample s;
    long long t;
    if (sscanf(line + (b ? 3 : 0), "%lld,%f,%f,%f,%f,%f,%f", &t, &s.gx, &s.gy, &s.gz, &s.ax,
               &s.ay, &s.az) != 7)
      continue;
    s.t_us = t + kLeadUs;
    (b ? run->samples_b : run->samples).push_back(s);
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

static bool calibrate(Pipeline& p, const std::vector<Sample>& all, bool have_cal, const float* cal) {
  if (all.empty()) return false;
  if (have_cal) {
    p.yaw.set_calibration(cal, cal + 3);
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

bool calibrate_for_replay(Pipeline& p, const CsvRun& run) {
  return calibrate(p, run.samples, run.have_cal, run.cal);
}

bool calibrate_b_for_replay(Pipeline& p, const CsvRun& run) {
  return calibrate(p, run.samples_b, run.have_cal_b, run.cal_b);
}

static void apply(Pipeline& p, const std::vector<CsvRun::Drv>& d, size_t* di, int64_t t_us) {
  for (; *di < d.size() && d[*di].t_us <= t_us; ++*di)
    p.set_drive(d[*di].known, d[*di].pct, d[*di].level);
}
void apply_drive(Pipeline& p, const CsvRun& run, size_t* di, int64_t t_us) {
  apply(p, run.drv, di, t_us);
}
void apply_drive_b(Pipeline& p, const CsvRun& run, size_t* di, int64_t t_us) {
  apply(p, run.drv_b, di, t_us);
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

bool replay_csv_fleet(Fleet& f, FILE* file, const FleetStep& each) {
  CsvRun run;
  if (!read_csv(file, &run) || !calibrate_for_replay(f.train(0), run)) return false;
  const bool have_b = !run.samples_b.empty();
  if (have_b && !calibrate_b_for_replay(f.train(1), run)) return false;
  size_t ia = 0, ib = 0, di = 0, dib = 0;
  while (ia < run.samples.size() || ib < run.samples_b.size()) {
    // the earlier one next (A first on a tie)
    const bool a = ib >= run.samples_b.size() ||
                   (ia < run.samples.size() && run.samples[ia].t_us <= run.samples_b[ib].t_us);
    const Sample& s = a ? run.samples[ia++] : run.samples_b[ib++];
    if (a) apply_drive(f.train(0), run, &di, s.t_us);
    else apply_drive_b(f.train(1), run, &dib, s.t_us);
    f.feed(a ? 0 : 1, s);
    if (each) each(f, a ? 0 : 1, s);
  }
  return true;
}

bool replay_csv_fleet_file(Fleet& f, const char* path, const FleetStep& each) {
  FILE* file = fopen(path, "r");
  if (!file) return false;
  const bool ok = replay_csv_fleet(f, file, each);
  fclose(file);
  return ok;
}

bool replay_csv_file(Pipeline& p, const char* path, const ReplayStep& each) {
  FILE* f = fopen(path, "r");
  if (!f) return false;
  const bool ok = replay_csv(p, f, each);
  fclose(f);
  return ok;
}

}  // namespace tracking
