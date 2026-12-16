#include "station_stop.h"

#include <algorithm>
#include <cmath>

namespace tracking {

void StationStop::reset() {
  st_ = CRUISE;
  t_ = still_ = 0;
}

void StationStop::release() {
  st_ = CRUISE;
  t_ = still_ = 0;
}

int StationStop::update(float dt, bool have, float d, bool stationary, int cruise,
                        float v) {
  t_ += dt;
  const float coast = v > 0 ? tau_ * v : coast_;  // from here to a stand
  const int crawl = std::min(cruise, p_.crawl_pct);
  switch (st_) {
    case CRUISE:
      if (!have) return cruise;
      if (d >= 0 && d <= p_.ramp_cm + coast) {
        st_ = APPROACH;
        t_ = 0;
      } else {
        return cruise;
      }
      [[fallthrough]];
    case APPROACH: {
      if (!have) {
        if (t_ > p_.lost_s) {  // lost it: drive on, try the next time round
          st_ = CRUISE;
          ++done_;
          return cruise;
        }
        return crawl;
      }
      t_ = 0;
      if (d <= coast) {
        st_ = STOPPING;
        cmd_d_ = d;
        cmd_v_ = v;
        still_ = 0;
        t_ = 0;
        return 0;
      }
      // linear from cruise at ramp_cm + coast to crawl at coast
      const float f = std::min(1.0f, (d - coast) / p_.ramp_cm);
      return std::max(crawl, int(std::lround(crawl + f * (cruise - crawl))));
    }
    case STOPPING:
      still_ = stationary ? still_ + dt : 0;
      if (still_ >= 0.3f || t_ > 5.0f) {
        if (have && still_ >= 0.3f) {  // learn: it coasted cmd_d_ - d
          err_ = d;
          const float coasted = cmd_d_ - d;
          coast_ = std::max(0.0f, coast_ + p_.learn * (coasted - coast_));
          if (cmd_v_ > 3 && coasted > 0)
            tau_ = std::max(0.2f, std::min(1.5f, tau_ + p_.learn * (coasted / cmd_v_ - tau_)));
        }
        ++stops_;
        st_ = WAIT;
        t_ = 0;
      }
      return 0;
    case WAIT:
      if (t_ >= p_.wait_s) {
        st_ = CRUISE;
        ++done_;
        t_ = 0;
        return cruise;
      }
      return 0;
  }
  return cruise;
}

}  // namespace tracking
