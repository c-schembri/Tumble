#pragma once

#include <tumble/memory.hpp>
#include "core/job_pool.hpp"
#include "core/packed_box.hpp"
#include "core/query_counter.hpp"
#include "core/wide_tree.hpp"
#include <algorithm>
#include <atomic>
#include <mutex>
#include <utility>

namespace tumble {

/// A dynamic bounding volume tree with insertion by surface area and rebuilds of just the parts that changed.
class Tree {
public:
  using Node = TreeNode;

  /// Returns the leaf that holds `value`.
  i32 insert(const Aabb &box, i32 value);
  void remove(i32 leaf);
  /// Replaces the bounds of a leaf by larger ones and grows its ancestors in place.
  void enlarge(i32 leaf, const Aabb &box);
  /// Rebuilds the parts of the tree above enlarged leaves.
  void rebuild(JobPool &jobs);
  /// Announces queries. Once there were enough of them since the last change, the tree prepares itself to answer more
  /// in half the time. May be called from several threads at once. Changes the order in which queries visit leaves.
  void expect_queries(i64 count) const;

  i32 leaf_count() const
  {
    return leaf_count_;
  }

  i32 root() const
  {
    return root_;
  }

  const Node &node(i32 index) const
  {
    return nodes_[index];
  }

  /// Breaks a contract when links, bounds or the leaf count are inconsistent.
  void validate() const;

  /// Calls visit(value) for every leaf that overlaps `box` until it returns false.
  template <class Visit>
  void query(const Aabb &box, Visit &&visit) const;

  /// Visits the leaves whose bounds, grown by `extent`, are hit by origin + t * direction with t in [0, max_t], roughly
  /// front to back. visit(value, max_t) returns the new max_t; a negative value stops.
  template <class Visit>
  void raycast(Vec3 origin, Vec3 direction, Vec3 extent, f32 max_t, Visit &&visit) const;

private:
  static constexpr i32 stack_limit = 512;

  // A leaf or an unchanged subtree that a rebuild moves as a whole.
  struct Item {
    PackedBox box;
    // Times two.
    Vec3 center;
    i32 node;
  };

  // Subtrees to join under `parent`, and the count - 1 free nodes to do it with.
  struct Range {
    Item *items;
    const i32 *free_nodes;
    i32 count;
    i32 parent;

    i32 top() const
    {
      return count == 1 ? items->node : *free_nodes;
    }
  };

  i32 allocate();
  void release(i32 index);
  i32 best_sibling(const Aabb &box) const;
  void refit(i32 index);
  bool rotate(i32 parent, i32 &keep, i32 &other);
  void replace_child(i32 parent, i32 old_child, i32 new_child);
  void collect_items();
  std::pair<Range, Range> split(const Range &range);
  void build(const Range &range);

  Array<Node> nodes_;
  i32 root_ = -1;
  i32 first_free_ = -1;
  i32 leaf_count_ = 0;

  QueryCounter query_counter_;
  mutable std::mutex wide_mutex_;
  mutable WideTree wide_;
  // Whether wide_ is up to date.
  mutable std::atomic<bool> has_wide_{false};

  // Scratch memory of rebuild().
  Array<Item> items_;
  Array<i32> free_nodes_;
  Array<Range> ranges_;
};

template <class Visit>
void Tree::query(const Aabb &box, Visit &&visit) const
{
  if (root_ < 0) {
    return;
  }
  if (has_wide_.load(std::memory_order_acquire)) {
    wide_.query(box, visit);
    return;
  }

#if TUMBLE_AVX2
  // The fourth lane of a node holds an index, so the result for it is masked out.
  const __m128 query_lo = _mm_setr_ps(box.lo.x, box.lo.y, box.lo.z, -FLT_MAX);
  const __m128 query_hi = _mm_setr_ps(box.hi.x, box.hi.y, box.hi.z, FLT_MAX);
  const auto overlaps = [&](const Node &node) {
    const __m128 lo = _mm_load_ps(&node.lo.x);
    const __m128 hi = _mm_load_ps(&node.hi.x);
    const __m128 inside = _mm_and_ps(_mm_cmple_ps(lo, query_hi), _mm_cmple_ps(query_lo, hi));
    return (_mm_movemask_ps(inside) & 7) == 7;
  };
#else
  const auto overlaps = [&](const Node &node) {
    return node.box().overlaps(box);
  };
#endif

  i32 stack[stack_limit];
  i32 stack_size = 0;
  stack[stack_size++] = root_;
  while (stack_size > 0) {
    const Node &node = nodes_[stack[--stack_size]];
    if (!overlaps(node)) {
      continue;
    }

    if (node.is_leaf()) {
      if (!visit(node.value())) {
        return;
      }
    } else if (stack_size + 2 <= stack_limit) {
      stack[stack_size++] = node.child_a;
      stack[stack_size++] = node.child_b;
    }
  }
}

template <class Visit>
void Tree::raycast(Vec3 origin, Vec3 direction, Vec3 extent, f32 max_t, Visit &&visit) const
{
  if (root_ < 0) {
    return;
  }
  if (has_wide_.load(std::memory_order_acquire)) {
    wide_.raycast(origin, direction, extent, max_t, visit);
    return;
  }

  // Zero components become a huge reciprocal of the right sign.
  const auto reciprocal = [](f32 x) {
    return 1.0f / (std::fabs(x) > 1e-20f ? x : std::copysign(1e-20f, x));
  };
  const Vec3 inverse_direction{reciprocal(direction.x), reciprocal(direction.y), reciprocal(direction.z)};

  // Where the ray enters a node, FLT_MAX when it misses.
  const auto entry_of = [&](i32 index) {
    const Node &node = nodes_[index];
    const Vec3 a = mul(node.lo - extent - origin, inverse_direction);
    const Vec3 b = mul(node.hi + extent - origin, inverse_direction);
    const Vec3 near = min(a, b);
    const Vec3 far = max(a, b);
    const f32 enter = std::max(std::max(near.x, near.y), std::max(near.z, 0.0f));
    const f32 exit = std::min(std::min(far.x, far.y), far.z);
    return enter <= exit * 1.000001f ? enter : FLT_MAX;
  };

  struct Entry {
    i32 node;
    f32 t;
  };

  Entry stack[stack_limit];
  i32 stack_size = 0;
  const auto push = [&](Entry entry) {
    if (entry.t <= max_t && stack_size < stack_limit) {
      stack[stack_size++] = entry;
    }
  };

  push({root_, entry_of(root_)});
  while (stack_size > 0) {
    const Entry entry = stack[--stack_size];
    if (entry.t > max_t) {
      continue;
    }

    const Node &node = nodes_[entry.node];
    if (node.is_leaf()) {
      max_t = visit(node.value(), max_t);
      if (max_t < 0) {
        return;
      }
      continue;
    }

    // The nearer child goes on top.
    Entry near{node.child_a, entry_of(node.child_a)};
    Entry far{node.child_b, entry_of(node.child_b)};
    if (far.t <= near.t) {
      std::swap(near, far);
    }
    push(far);
    push(near);
  }
}

} // namespace tumble
