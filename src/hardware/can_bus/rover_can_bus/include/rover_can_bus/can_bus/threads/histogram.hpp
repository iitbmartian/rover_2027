// Counts values in power-of-two buckets, for timing the receive thread. No ROS, no allocation.
// One thread records, any thread may read (relaxed atomics: a read is a close snapshot, not exact).
#pragma once

#include <array>
#include <atomic>
#include <cstdint>

namespace rover_can_bus
{

class Log2Histogram
{
public:
  static constexpr int kBuckets = 65;  // 0 and 1..64 significant bits

  // Bucket b holds the values with b significant bits: 0 is bucket 0, 1 is 1, 2..3 is 2, 4..7 is 3.
  void record(uint64_t value)
  {
    if (value > max_.load(kRelaxed)) {  // first, so a reader never sees a count above max()
      max_.store(value, kRelaxed);
    }
    const int bucket = (value == 0 ? 0 : 64 - __builtin_clzll(value));
    counts_[bucket].store(counts_[bucket].load(kRelaxed) + 1, kRelaxed);
    total_.store(total_.load(kRelaxed) + 1, kRelaxed);
  }

  uint64_t count() const {return total_.load(kRelaxed);}
  uint64_t max() const {return max_.load(kRelaxed);}

  // The value that fraction q (0..1) of the records do not exceed, as the top of its bucket (so up
  // to twice too high), never above max(). 0 when empty.
  uint64_t percentile(double q) const
  {
    std::array<uint64_t, kBuckets> counts;
    uint64_t total = 0;
    for (int i = 0; i < kBuckets; ++i) {
      counts[i] = counts_[i].load(kRelaxed);
      total += counts[i];
    }
    if (total == 0) {
      return 0;
    }
    const double wanted = q * static_cast<double>(total);
    uint64_t seen = 0;
    for (int i = 0; i < kBuckets; ++i) {
      seen += counts[i];
      if (counts[i] > 0 && static_cast<double>(seen) >= wanted) {
        const uint64_t top = i == 0 ? 0 : (i >= 64 ? UINT64_MAX : (uint64_t{1} << i) - 1);
        const uint64_t largest = max();
        return top < largest ? top : largest;
      }
    }
    return max();
  }

private:
  static constexpr auto kRelaxed = std::memory_order_relaxed;
  std::array<std::atomic<uint64_t>, kBuckets> counts_{};
  std::atomic<uint64_t> total_{0};
  std::atomic<uint64_t> max_{0};
};

}  // namespace rover_can_bus
