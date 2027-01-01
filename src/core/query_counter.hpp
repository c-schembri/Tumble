#pragma once

#include <tumble/types.hpp>
#include <atomic>

namespace tumble {

/// Counts queries from many threads without making them wait for each other.
class QueryCounter {
public:
  /// Returns about how many queries this thread counted since the last reset.
  i64 add(i64 count) const
  {
    return slots_[thread_slot()].count.fetch_add(count, std::memory_order_relaxed) + count;
  }

  void reset() const
  {
    for (Slot &slot : slots_) {
      slot.count.store(0, std::memory_order_relaxed);
    }
  }

private:
  static constexpr u32 slot_count = 16;

  struct alignas(64) Slot {
    std::atomic<i64> count{0};
  };

  static u32 thread_slot()
  {
    static std::atomic<u32> next_slot{0};
    thread_local const u32 slot = next_slot.fetch_add(1, std::memory_order_relaxed) % slot_count;
    return slot;
  }

  mutable Slot slots_[slot_count];
};

} // namespace tumble
