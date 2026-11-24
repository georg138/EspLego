#pragma once
#include <atomic>
#include <cstddef>

namespace tracking {

// Single-producer / single-consumer ring buffer, lock-free. Capacity must be a
// power of two; the storage is supplied by the caller (so it can live in PSRAM).
// push() on a full ring drops the item and counts it.
template <typename T>
class SpscRing {
 public:
  void init(T* storage, size_t capacity) {
    buf_ = storage;
    mask_ = capacity - 1;
    head_.store(0);
    tail_.store(0);
    dropped_.store(0);
  }
  bool push(const T& v) {
    const size_t h = head_.load(std::memory_order_relaxed);
    if (h - tail_.load(std::memory_order_acquire) > mask_) {
      dropped_.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
    buf_[h & mask_] = v;
    head_.store(h + 1, std::memory_order_release);
    return true;
  }
  bool pop(T& v) {
    const size_t t = tail_.load(std::memory_order_relaxed);
    if (t == head_.load(std::memory_order_acquire)) return false;
    v = buf_[t & mask_];
    tail_.store(t + 1, std::memory_order_release);
    return true;
  }
  size_t size() const { return head_.load() - tail_.load(); }
  size_t dropped() const { return dropped_.load(); }
  void clear() { tail_.store(head_.load()); }

 private:
  T* buf_ = nullptr;
  size_t mask_ = 0;
  std::atomic<size_t> head_{0}, tail_{0}, dropped_{0};
};

}  // namespace tracking
