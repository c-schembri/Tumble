#include "world/pair_map.hpp"
#include <algorithm>

namespace tumble {

u64 PairMap::key_of(i32 collider_a, i32 collider_b)
{
  const u32 lower = u32(std::min(collider_a, collider_b));
  const u32 upper = u32(std::max(collider_a, collider_b));
  return u64(lower) << 32 | upper;
}

void PairMap::insert(u64 key, i32 contact)
{
  if ((count_ + 1) * 2 > slots_.size()) {
    grow();
  }

  std::size_t index = hash(key) & mask_;
  while (slots_[index].key != no_key) {
    index = (index + 1) & mask_;
  }
  slots_[index] = {key, contact};
  count_++;
}

void PairMap::erase(u64 key)
{
  std::size_t hole = hash(key) & mask_;
  while (slots_[hole].key != key) {
    hole = (hole + 1) & mask_;
  }

  // Shift later entries back into the hole, which keeps probe sequences intact without tombstones.
  for (std::size_t i = (hole + 1) & mask_; slots_[i].key != no_key; i = (i + 1) & mask_) {
    const std::size_t home = hash(slots_[i].key) & mask_;
    const bool may_move = ((i - home) & mask_) >= ((i - hole) & mask_);
    if (may_move) {
      slots_[hole] = slots_[i];
      hole = i;
    }
  }
  slots_[hole] = {};
  count_--;
}

void PairMap::grow()
{
  const Array<Slot> old = std::move(slots_);
  slots_.assign(std::max<std::size_t>(64, old.size() * 2), Slot{});
  mask_ = slots_.size() - 1;
  count_ = 0;
  for (const Slot &slot : old) {
    if (slot.key != no_key) {
      insert(slot.key, slot.contact);
    }
  }
}

} // namespace tumble
