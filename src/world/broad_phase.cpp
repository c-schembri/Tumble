#include "world/world_impl.hpp"

namespace tumble {

void WorldImpl::find_pairs()
{
  if (moved_colliders.empty()) {
    return;
  }

  moving_tree.rebuild(jobs);
  static_tree.expect_queries(i64(moved_colliders.size()));
  constexpr i32 chunk_size = 32;
  const i32 moved_count = i32(moved_colliders.size());
  const i32 chunk_count = (moved_count + chunk_size - 1) / chunk_size;
  if (i32(pair_chunks.size()) < chunk_count) {
    pair_chunks.resize(static_cast<std::size_t>(chunk_count));
  }

  jobs.parallel_for(moved_count, chunk_size, [&](i32 begin, i32 end) {
    Array<std::pair<i32, i32>> &found = pair_chunks[begin / chunk_size];
    found.clear();
    for (i32 i = begin; i < end; i++) {
      const i32 index = moved_colliders[i];
      const ColliderRecord &collider = colliders[index];
      if (!collider.alive || collider.leaf < 0) {
        continue;
      }

      const std::size_t first_found = found.size();
      const auto visit = [&](i32 other) {
        // A pair in which both moved is found twice. Keep the one that the lower index finds.
        const bool is_duplicate = other == index || (colliders[other].moved && other < index);
        const bool is_new = !is_duplicate && should_collide(index, other) &&
          pairs.find(PairMap::key_of(index, other)) < 0;
        if (is_new && (!pair_filter || pair_filter(collider_handle(index), collider_handle(other)))) {
          found.push_back({index, other});
        }
        return true;
      };
      moving_tree.query(collider.fat_bounds, visit);

      const bool is_static = bodies[collider.body].type == BodyType::static_body;
      if (!is_static || collider.trigger) {
        static_tree.query(collider.fat_bounds, visit);
      }
      // The order must not depend on that of the trees, which queries of the user may have changed.
      std::sort(found.begin() + std::ptrdiff_t(first_found), found.end());
    }
  });

  for (i32 chunk = 0; chunk < chunk_count; chunk++) {
    for (const auto &[collider_a, collider_b] : pair_chunks[chunk]) {
      create_contact(collider_a, collider_b);
    }
  }
  for (const i32 collider : moved_colliders) {
    colliders[collider].moved = false;
  }
  moved_colliders.clear();
}

} // namespace tumble
