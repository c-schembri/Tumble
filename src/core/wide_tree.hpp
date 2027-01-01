#pragma once

#include <tumble/memory.hpp>
#include "core/simd.hpp"
#include <algorithm>
#include <bit>
#include <climits>
#include <span>

namespace tumble {

/// A node of Tree.
struct alignas(32) TreeNode {
  Vec3 lo;
  // -1 for leaves.
  i32 child_a;
  Vec3 hi;
  // The user's value for leaves.
  i32 child_b;
  // The next free node for unused nodes.
  i32 parent;
  // Whether the bounds of a leaf below grew since the last rebuild.
  bool enlarged;

  bool is_leaf() const
  {
    return child_a < 0;
  }

  i32 value() const
  {
    return child_b;
  }

  Aabb box() const
  {
    return {lo, hi};
  }
};

/// A copy of a binary tree with eight children per node, which answers queries several times faster. Leaves can grow,
/// but anything else needs a new copy.
class WideTree {
public:
  void build(std::span<const TreeNode> nodes, i32 root);

  /// `leaf` is the index of the leaf in the binary tree.
  void enlarge(i32 leaf, const Aabb &box);

  /// See Tree.
  template <class Visit>
  void query(const Aabb &box, Visit &&visit) const;
  template <class Visit>
  void raycast(Vec3 origin, Vec3 direction, Vec3 extent, f32 max_t, Visit &&visit) const;

private:
  static constexpr i32 stack_limit = 1024;
  static constexpr i32 no_child = INT_MAX;

  struct alignas(64) Node {
    f32 lo[3][8];
    f32 hi[3][8];
    // The index of a node, ~value for leaves, or no_child.
    i32 child[8];
    // The place of this node in its parent, -1 for the root.
    i32 parent_slot;
  };

  // A node that was added but has no children yet.
  struct Pending {
    i32 wide;
    i32 binary;
  };

  Array<Node> nodes_;
  // Where each leaf of the binary tree went: node * 8 + lane.
  Array<i32> leaf_slots_;
  Array<Pending> pending_;
};

template <class Visit>
void WideTree::query(const Aabb &box, Visit &&visit) const
{
  const Vec3x8 box_lo(box.lo);
  const Vec3x8 box_hi(box.hi);
  i32 stack[stack_limit];
  i32 stack_size = 0;
  stack[stack_size++] = 0;
  while (stack_size > 0) {
    const Node &node = nodes_[std::size_t(stack[--stack_size])];
    const Float8 below = (Float8::load(node.lo[0]) <= box_hi.x) & (Float8::load(node.lo[1]) <= box_hi.y) &
      (Float8::load(node.lo[2]) <= box_hi.z);
    const Float8 above = (Float8::load(node.hi[0]) >= box_lo.x) & (Float8::load(node.hi[1]) >= box_lo.y) &
      (Float8::load(node.hi[2]) >= box_lo.z);
    // The bounds of missing children are not numbers, so they overlap nothing.
    for (u32 lanes = u32(move_mask(below & above)); lanes != 0; lanes &= lanes - 1) {
      const i32 child = node.child[std::countr_zero(lanes)];
      if (child >= 0) {
        stack[stack_size++] = child;
      } else if (!visit(~child)) {
        return;
      }
    }
  }
}

template <class Visit>
void WideTree::raycast(Vec3 origin, Vec3 direction, Vec3 extent, f32 max_t, Visit &&visit) const
{
  // Zero components become a huge reciprocal of the right sign.
  const auto reciprocal = [](f32 x) {
    return 1.0f / (std::fabs(x) > 1e-20f ? x : std::copysign(1e-20f, x));
  };
  const Vec3x8 inverse(Vec3{reciprocal(direction.x), reciprocal(direction.y), reciprocal(direction.z)});
  const Vec3x8 lower_origin(origin + extent);
  const Vec3x8 upper_origin(origin - extent);

  struct Entry {
    i32 child;
    f32 t;
  };

  Entry stack[stack_limit];
  i32 stack_size = 0;
  stack[stack_size++] = {0, 0};
  while (stack_size > 0) {
    const Entry entry = stack[--stack_size];
    if (entry.t > max_t) {
      continue;
    }
    if (entry.child < 0) {
      max_t = visit(~entry.child, max_t);
      if (max_t < 0) {
        return;
      }
      continue;
    }

    const Node &node = nodes_[std::size_t(entry.child)];
    const Float8 x0 = (Float8::load(node.lo[0]) - lower_origin.x) * inverse.x;
    const Float8 x1 = (Float8::load(node.hi[0]) - upper_origin.x) * inverse.x;
    const Float8 y0 = (Float8::load(node.lo[1]) - lower_origin.y) * inverse.y;
    const Float8 y1 = (Float8::load(node.hi[1]) - upper_origin.y) * inverse.y;
    const Float8 z0 = (Float8::load(node.lo[2]) - lower_origin.z) * inverse.z;
    const Float8 z1 = (Float8::load(node.hi[2]) - upper_origin.z) * inverse.z;
    const Float8 enter = max(max(min(x0, x1), min(y0, y1)), max(min(z0, z1), Float8::zero()));
    const Float8 exit = min(min(max(x0, x1), max(y0, y1)), min(max(z0, z1), Float8(max_t)));
    alignas(32) f32 enter_t[8];
    enter.store(enter_t);

    // Keep the children sorted, with the nearest on top.
    const i32 first_child = stack_size;
    for (u32 lanes = u32(move_mask(enter <= exit * Float8(1.000001f))); lanes != 0; lanes &= lanes - 1) {
      const i32 lane = std::countr_zero(lanes);
      if (node.child[lane] == no_child) {
        continue;
      }
      i32 slot = stack_size++;
      while (slot > first_child && stack[slot - 1].t < enter_t[lane]) {
        stack[slot] = stack[slot - 1];
        slot--;
      }
      stack[slot] = {node.child[lane], enter_t[lane]};
    }
  }
}

} // namespace tumble
