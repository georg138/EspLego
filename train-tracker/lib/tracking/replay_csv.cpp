#include "replay_csv.h"

#include <cstring>
#include <vector>

namespace tracking {

namespace {
constexpr int64_t kLeadUs = 1500000;  // the log starts 1.5 s into the pipeline's clock

struct Drv {
  int64_t t_us;
  bool known;
  int pct;
  float level;
};
}  // namespace

bool replay_csv(Pipeline& p, FILE* f, const ReplayStep& each) {
  std::vector<Sample> all;
  std::vector<Drv> drv;
  float cal[6];
  bool have_cal = false;
  char line[256];
  while (fgets(line, sizeof line, f)) {
    long long dt_us = 0;
    int known = 0, pct = 0;
    if (strncmp(line, "#drv,", 5) == 0) {
      float level = -1;
      if (sscanf(line + 5, "%lld,%d,%d,%f", &dt_us, &known, &pct, &level) >= 3)
        drv.push_back({dt_us + kLeadUs, known != 0, pct, level});
      continue;
    }
    if (strncmp(line, "#cal,", 5) == 0) {
      have_cal = sscanf(line + 5, "%f,%f,%f,%f,%f,%f", &cal[0], &cal[1], &cal[2], &cal[3],
                        &cal[4], &cal[5]) == 6;
      continue;
    }
    Sample s;
    long long t;
    if (sscanf(line, "%lld,%f,%f,%f,%f,%f,%f", &t, &s.gx, &s.gy, &s.gz, &s.ax, &s.ay, &s.az) != 7)
      continue;
    s.t_us = t + kLeadUs;
    all.push_back(s);
  }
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
  if (!p.yaw.calibrated()) return false;
  size_t di = 0;
  for (const auto& s : all) {
    for (; di < drv.size() && drv[di].t_us <= s.t_us; di++)
      p.set_drive(drv[di].known, drv[di].pct, drv[di].level);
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
