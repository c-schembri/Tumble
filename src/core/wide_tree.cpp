#include "core/wide_tree.hpp"
#include <limits>

namespace tumble {
namespace {

f32 area(const TreeNode &node)
{
  const Vec3 size = node.hi - node.lo;
  return size.x * size.y + size.y * size.z + size.z * size.x;
}

// Overlaps nothing, not even an endless box: every comparison with it is false.
constexpr Vec3 nowhere = Vec3::splat(std::numeric_limits<f32>::quiet_NaN());

} // namespace

void WideTree::build(std::span<const TreeNode> binary, i32 root)
{
  nodes_.clear();
  leaf_slots_.resize(binary.size());
  pending_.clear();
  nodes_.emplace_back().parent_slot = -1;
  pending_.push_back({0, root});

  while (!pending_.empty()) {
    const Pending current = pending_.back();
    pending_.pop_back();

    // Open the largest inner node until there are eight children.
    i32 children[8] = {current.binary};
    i32 count = 1;
    while (count < 8) {
      i32 largest = -1;
      f32 largest_area = -1;
      for (i32 i = 0; i < count; i++) {
        const TreeNode &child = binary[std::size_t(children[i])];
        if (!child.is_leaf() && area(child) > largest_area) {
          largest_area = area(child);
          largest = i;
        }
      }
      if (largest < 0) {
        break;
      }
      const TreeNode &opened = binary[std::size_t(children[largest])];
      children[largest] = opened.child_a;
      children[count++] = opened.child_b;
    }

    for (i32 lane = 0; lane < 8; lane++) {
      const bool is_missing = lane >= count;
      const Aabb box = is_missing ? Aabb{nowhere, nowhere} : binary[std::size_t(children[lane])].box();
      const i32 slot = current.wide * 8 + lane;
      i32 child = no_child;
      if (!is_missing && binary[std::size_t(children[lane])].is_leaf()) {
        child = ~binary[std::size_t(children[lane])].value();
        leaf_slots_[std::size_t(children[lane])] = slot;
      } else if (!is_missing) {
        child = i32(nodes_.size());
        nodes_.emplace_back().parent_slot = slot;
        pending_.push_back({child, children[lane]});
      }

      Node &node = nodes_[std::size_t(current.wide)];
      node.child[lane] = child;
      for (i32 axis = 0; axis < 3; axis++) {
        node.lo[axis][lane] = box.lo[axis];
        node.hi[axis][lane] = box.hi[axis];
      }
    }
  }
}

void WideTree::enlarge(i32 leaf, const Aabb &box)
{
  i32 slot = leaf_slots_[std::size_t(leaf)];
  while (slot >= 0) {
    Node &node = nodes_[std::size_t(slot / 8)];
    const i32 lane = slot % 8;
    bool has_grown = false;
    for (i32 axis = 0; axis < 3; axis++) {
      f32 &lo = node.lo[axis][lane];
      f32 &hi = node.hi[axis][lane];
      has_grown |= box.lo[axis] < lo || box.hi[axis] > hi;
      lo = std::min(lo, box.lo[axis]);
      hi = std::max(hi, box.hi[axis]);
    }
    if (!has_grown) {
      return;
    }
    slot = node.parent_slot;
  }
}

} // namespace tumble
