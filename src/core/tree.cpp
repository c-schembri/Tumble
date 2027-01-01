#include "core/tree.hpp"
#include <tumble/detail/contract.hpp>

namespace tumble {
namespace {

// Half the surface area, which is all that comparisons need.
f32 area(const Vec3 &lo, const Vec3 &hi)
{
  const Vec3 size = hi - lo;
  return size.x * size.y + size.y * size.z + size.z * size.x;
}

template <class A, class B>
f32 union_area(const A &a, const B &b)
{
  return area(min(a.lo, b.lo), max(a.hi, b.hi));
}

} // namespace

i32 Tree::allocate()
{
  if (first_free_ >= 0) {
    const i32 index = first_free_;
    first_free_ = nodes_[index].parent;
    return index;
  }

  nodes_.emplace_back();
  return i32(nodes_.size()) - 1;
}

void Tree::release(i32 index)
{
  nodes_[index].parent = first_free_;
  first_free_ = index;
}

void Tree::replace_child(i32 parent, i32 old_child, i32 new_child)
{
  if (parent < 0) {
    root_ = new_child;
    return;
  }

  Node &node = nodes_[parent];
  if (node.child_a == old_child) {
    node.child_a = new_child;
  } else {
    node.child_b = new_child;
  }
}

void Tree::refit(i32 index)
{
  Node &node = nodes_[index];
  const Node &a = nodes_[node.child_a];
  const Node &b = nodes_[node.child_b];
  node.lo = min(a.lo, b.lo);
  node.hi = max(a.hi, b.hi);
}

// Descends greedily by surface area cost to the node that a new leaf should be joined with.
i32 Tree::best_sibling(const Aabb &box) const
{
  i32 index = root_;
  while (!nodes_[index].is_leaf()) {
    const Node &node = nodes_[index];
    const f32 combined = union_area(node, box);
    const f32 cost_here = 2 * combined;
    const f32 inherited = 2 * (combined - area(node.lo, node.hi));
    const auto cost_below = [&](i32 child_index) {
      const Node &child = nodes_[child_index];
      const f32 old_area = child.is_leaf() ? 0 : area(child.lo, child.hi);
      return union_area(child, box) - old_area + inherited;
    };

    const f32 cost_a = cost_below(node.child_a);
    const f32 cost_b = cost_below(node.child_b);
    if (cost_here < cost_a && cost_here < cost_b) {
      break;
    }
    index = cost_a < cost_b ? node.child_a : node.child_b;
  }
  return index;
}

// Swaps the child `keep` of `parent` with a grandchild below the child `other` when that shrinks the tree.
bool Tree::rotate(i32 parent, i32 &keep, i32 &other)
{
  Node &sibling = nodes_[other];
  if (sibling.is_leaf()) {
    return false;
  }

  const Node &kept = nodes_[keep];
  const f32 area_without_a = union_area(kept, nodes_[sibling.child_b]);
  const f32 area_without_b = union_area(kept, nodes_[sibling.child_a]);
  if (std::min(area_without_a, area_without_b) >= area(sibling.lo, sibling.hi)) {
    return false;
  }

  i32 &grandchild = area_without_a < area_without_b ? sibling.child_a : sibling.child_b;
  std::swap(keep, grandchild);
  nodes_[keep].parent = parent;
  nodes_[grandchild].parent = other;
  refit(other);
  sibling.enlarged = nodes_[sibling.child_a].enlarged || nodes_[sibling.child_b].enlarged;
  return true;
}

i32 Tree::insert(const Aabb &box, i32 value)
{
  has_wide_.store(false, std::memory_order_relaxed);
  const i32 leaf = allocate();
  nodes_[leaf] = {box.lo, -1, box.hi, value, -1, false};
  leaf_count_++;
  if (root_ < 0) {
    root_ = leaf;
    return leaf;
  }

  const i32 sibling = best_sibling(box);
  const i32 parent = allocate();
  const Node old = nodes_[sibling];
  nodes_[parent] = {min(old.lo, box.lo), sibling, max(old.hi, box.hi), leaf, old.parent, old.enlarged};
  nodes_[sibling].parent = parent;
  nodes_[leaf].parent = parent;
  replace_child(old.parent, sibling, parent);

  for (i32 ancestor = old.parent; ancestor >= 0; ancestor = nodes_[ancestor].parent) {
    Node &node = nodes_[ancestor];
    if (!rotate(ancestor, node.child_a, node.child_b)) {
      rotate(ancestor, node.child_b, node.child_a);
    }
    refit(ancestor);
  }
  return leaf;
}

void Tree::remove(i32 leaf)
{
  has_wide_.store(false, std::memory_order_relaxed);
  leaf_count_--;
  const i32 parent = nodes_[leaf].parent;
  release(leaf);
  if (parent < 0) {
    root_ = -1;
    return;
  }

  // The sibling takes the place of the parent.
  const Node removed = nodes_[parent];
  const i32 sibling = removed.child_a == leaf ? removed.child_b : removed.child_a;
  release(parent);
  nodes_[sibling].parent = removed.parent;
  replace_child(removed.parent, parent, sibling);

  for (i32 ancestor = removed.parent; ancestor >= 0; ancestor = nodes_[ancestor].parent) {
    refit(ancestor);
  }
}

void Tree::enlarge(i32 leaf, const Aabb &box)
{
  Node &enlarged_leaf = nodes_[leaf];
  enlarged_leaf.lo = box.lo;
  enlarged_leaf.hi = box.hi;
  enlarged_leaf.enlarged = true;
  if (has_wide_.load(std::memory_order_relaxed)) {
    wide_.enlarge(leaf, box);
  }

  for (i32 ancestor = enlarged_leaf.parent; ancestor >= 0; ancestor = nodes_[ancestor].parent) {
    Node &node = nodes_[ancestor];
    if (node.enlarged && node.box().contains(box)) {
      break;
    }

    node.lo = min(node.lo, box.lo);
    node.hi = max(node.hi, box.hi);
    node.enlarged = true;
  }
}

// Takes the enlarged part of the tree apart into its subtrees and the nodes that joined them.
void Tree::collect_items()
{
  items_.clear();
  free_nodes_.clear();

  i32 stack[stack_limit];
  i32 stack_size = 0;
  stack[stack_size++] = root_;
  while (stack_size > 0) {
    const i32 index = stack[--stack_size];
    Node &node = nodes_[index];
    const bool keep_whole = node.is_leaf() || !node.enlarged || stack_size + 2 > stack_limit;
    if (keep_whole) {
      node.enlarged = false;
      items_.push_back({PackedBox(node.box()), node.lo + node.hi, index});
      continue;
    }

    stack[stack_size++] = node.child_a;
    stack[stack_size++] = node.child_b;
    free_nodes_.push_back(index);
  }
}

void Tree::rebuild(JobPool &jobs)
{
  if (root_ < 0 || !nodes_[root_].enlarged) {
    return;
  }

  has_wide_.store(false, std::memory_order_relaxed);
  collect_items();
  const Range all{items_.data(), free_nodes_.data(), i32(items_.size()), -1};
  root_ = all.top();

  // Split the large ranges here and hand the small ones to the threads. A binary tree has one inner node less than it
  // has leaves, so every range knows its nodes in advance and the result does not depend on the order of work.
  constexpr i32 task_size = 256;
  ranges_.clear();
  Array<Range> large{all};
  while (!large.empty()) {
    const Range range = large.back();
    large.pop_back();
    if (range.count <= task_size) {
      ranges_.push_back(range);
      continue;
    }

    const auto [first, second] = split(range);
    large.push_back(first);
    large.push_back(second);
  }

  jobs.parallel_for(i32(ranges_.size()), 1, [&](i32 begin, i32 end) {
    for (i32 i = begin; i < end; i++) {
      build(ranges_[i]);
    }
  });
}

void Tree::expect_queries(i64 count) const
{
  if (root_ < 0 || has_wide_.load(std::memory_order_relaxed)) {
    return;
  }

  // Copying a leaf into the wide tree costs about a fourth of what that saves per query.
  const bool is_worthwhile = query_counter_.add(count) * 2 > leaf_count_;
  if (!is_worthwhile) {
    return;
  }
  const std::unique_lock lock(wide_mutex_, std::try_to_lock);
  if (lock && !has_wide_.load(std::memory_order_relaxed)) {
    wide_.build(nodes_, root_);
    query_counter_.reset();
    has_wide_.store(true, std::memory_order_release);
  }
}

void Tree::build(const Range &range)
{
  if (range.count == 1) {
    nodes_[range.items->node].parent = range.parent;
    return;
  }

  const auto [first, second] = split(range);
  build(first);
  build(second);
}

namespace {

i32 longest_axis(Vec3 size)
{
  if (size.x > size.y) {
    return size.x > size.z ? 0 : 2;
  }
  return size.y > size.z ? 1 : 2;
}

constexpr i32 bin_limit = 12;

struct Bins {
  i32 count = 0;
  PackedBox boxes[bin_limit];
  i32 item_counts[bin_limit] = {};
};

// Returns the last bin of the first half, or -1 when no split separates the items.
i32 best_split(const Bins &bins, i32 item_count)
{
  const auto cost_of = [](const PackedBox &box, i32 items) {
    return items > 0 ? box.area() * f32(items) : 0;
  };

  f32 cost_from[bin_limit];
  PackedBox box;
  i32 items = 0;
  for (i32 i = bins.count - 1; i > 0; i--) {
    box.add(bins.boxes[i]);
    items += bins.item_counts[i];
    cost_from[i] = cost_of(box, items);
  }

  i32 best = -1;
  f32 best_cost = FLT_MAX;
  box = {};
  items = 0;
  for (i32 i = 0; i + 1 < bins.count; i++) {
    box.add(bins.boxes[i]);
    items += bins.item_counts[i];
    if (items == 0 || items == item_count) {
      continue;
    }

    const f32 cost = cost_of(box, items) + cost_from[i + 1];
    if (cost < best_cost) {
      best_cost = cost;
      best = i;
    }
  }
  return best;
}

} // namespace

// Creates the top node of a range that has at least two items and returns the two halves.
std::pair<Tree::Range, Tree::Range> Tree::split(const Range &range)
{
  Item *const items = range.items;
  const i32 count = range.count;
  PackedBox box;
  i32 middle = 1;
  if (count == 2) {
    box.add(items[0].box);
    box.add(items[1].box);
  } else {
    Aabb centers;
    for (i32 i = 0; i < count; i++) {
      box.add(items[i].box);
      centers.add(items[i].center);
    }

    const Vec3 size = centers.hi - centers.lo;
    const i32 axis = longest_axis(size);
    middle = count / 2;
    if (size[axis] > 0) {
      Bins bins;
      bins.count = std::min(bin_limit, count + 1);
      const f32 scale = f32(bins.count) * 0.9999f / size[axis];
      const f32 lowest = centers.lo[axis];
      const auto bin_of = [&](const Item &item) {
        return i32((item.center[axis] - lowest) * scale);
      };

      for (i32 i = 0; i < count; i++) {
        const i32 bin = bin_of(items[i]);
        bins.boxes[bin].add(items[i].box);
        bins.item_counts[bin]++;
      }

      const i32 last_bin = best_split(bins, count);
      if (last_bin >= 0) {
        // Not std::partition(), which orders the items differently in every standard library.
        middle = 0;
        for (i32 i = 0; i < count; i++) {
          if (bin_of(items[i]) <= last_bin) {
            std::swap(items[middle], items[i]);
            middle++;
          }
        }
      }
    }
  }

  const i32 top = *range.free_nodes;
  const Range first{items, range.free_nodes + 1, middle, top};
  const Range second{items + middle, range.free_nodes + middle, count - middle, top};
  const Aabb bounds = box.unpack();
  nodes_[top] = {bounds.lo, first.top(), bounds.hi, second.top(), range.parent, false};
  return {first, second};
}

void Tree::validate() const
{
  if (root_ < 0) {
    return;
  }

  detail::require(nodes_[root_].parent == -1, "the tree root has a parent");
  i32 leaves = 0;
  Array<i32> stack{root_};
  while (!stack.empty()) {
    const i32 index = stack.back();
    stack.pop_back();
    const Node &node = nodes_[index];
    if (node.is_leaf()) {
      leaves++;
      continue;
    }

    for (const i32 child : {node.child_a, node.child_b}) {
      detail::require(nodes_[child].parent == index, "a tree node has the wrong parent");
      detail::require(node.box().contains(nodes_[child].box()), "a tree node does not contain its child");
      stack.push_back(child);
    }
  }
  detail::require(leaves == leaf_count_, "the tree has the wrong number of leaves");
}

} // namespace tumble
