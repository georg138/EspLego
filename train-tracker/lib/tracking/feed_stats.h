#pragma once
#include <cstdint>

namespace tracking {

// How long Pipeline::feed() takes per sample (microseconds), for the CPU budget of several
// trains: add() every call, roll() once a second. mean()/max() describe the last full
// second; peak() is the worst call since boot.
class FeedStats {
 public:
  void add(uint32_t us) {
    sum_ += us;
    ++n_;
    if (us > max_) max_ = us;
    if (us > peak_) peak_ = us;
  }
  void roll() {
    mean_ = n_ ? float(double(sum_) / n_) : 0.0f;
    last_max_ = max_;
    last_n_ = n_;
    sum_ = 0;
    n_ = 0;
    max_ = 0;
  }
  float mean() const { return mean_; }
  uint32_t max() const { return last_max_; }
  uint32_t peak() const { return peak_; }
  uint32_t calls() const { return last_n_; }  // per second: the sample rate it was fed at

 private:
  uint64_t sum_ = 0;
  uint32_t n_ = 0, max_ = 0, peak_ = 0, last_max_ = 0, last_n_ = 0;
  float mean_ = 0;
};

}  // namespace tracking
