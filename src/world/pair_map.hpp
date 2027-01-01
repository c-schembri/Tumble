#pragma once

#include <tumble/memory.hpp>
#include <tumble/types.hpp>

namespace tumble {

/// Maps pairs of colliders to their contact. A hash table with open addressing.
class PairMap {
public:
  /// The order of the two doesn't matter.
  static u64 key_of(i32 collider_a, i32 collider_b);

  /// Returns -1 when the pair has no contact.
  i32 find(u64 key) const
  {
    if (slots_.empty()) {
      return -1;
    }

    std::size_t index = hash(key) & mask_;
    while (slots_[index].key != key && slots_[index].key != no_key) {
      index = (index + 1) & mask_;
    }
    return slots_[index].contact;
  }

  void insert(u64 key, i32 contact);
  /// The key must exist.
  void erase(u64 key);

private:
  static constexpr u64 no_key = ~u64(0);

  struct Slot {
    u64 key = no_key;
    // -1 for unused slots.
    i32 contact = -1;
  };

  static std::size_t hash(u64 key)
  {
    key ^= key >> 32;
    key *= 0x9E3779B97F4A7C15ull;
    return std::size_t(key ^ (key >> 29));
  }

  void grow();

  Array<Slot> slots_;
  std::size_t count_ = 0;
  std::size_t mask_ = 0;
};

} // namespace tumble
