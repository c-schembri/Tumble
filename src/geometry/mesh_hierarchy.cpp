#include "core/packed_box.hpp"
#include "geometry/surface.hpp"
#include <bit>

namespace tumble {
namespace {

constexpr i32 bin_limit = 16;
constexpr i32 leaf_size = 4;

// The box of a triangle, with the number of the triangle in its unused fourth lane. A set exponent bit keeps that lane
// an ordinary number, because arithmetic on denormals is slow.
class Item {
public:
  Item() = default;

  Item(const Aabb &box, i32 triangle)
  {
    const f32 tagged = std::bit_cast<f32>(u32(triangle) | tag);
    alignas(32) const f32 lanes[8] = {box.lo.x, box.lo.y, box.lo.z, tagged, -box.hi.x, -box.hi.y, -box.hi.z, 0};
    box_.corners = Float8::load(lanes);
  }

  const PackedBox &box() const
  {
    return box_;
  }

  i32 triangle() const
  {
    alignas(32) f32 lanes[8];
    box_.corners.store(lanes);
    return i32(std::bit_cast<u32>(lanes[3]) & ~tag);
  }

private:
  static constexpr u32 tag = 0x40000000;

  PackedBox box_;
};

// Points in registers with four lanes, of which the last is ignored.
#if TUMBLE_AVX2
using Point4 = __m128;

// Times two.
TUMBLE_INLINE Point4 center_of(const Item &item)
{
  const __m256 corners = item.box().corners.v;
  return _mm_sub_ps(_mm256_castps256_ps128(corners), _mm256_extractf128_ps(corners, 1));
}

TUMBLE_INLINE Point4 splat(f32 value)
{
  return _mm_set1_ps(value);
}

TUMBLE_INLINE Point4 lower(Point4 a, Point4 b)
{
  return _mm_min_ps(a, b);
}

TUMBLE_INLINE Point4 upper(Point4 a, Point4 b)
{
  return _mm_max_ps(a, b);
}

TUMBLE_INLINE Vec3 to_vec3(Point4 point)
{
  alignas(16) f32 lanes[4];
  _mm_store_ps(lanes, point);
  return {lanes[0], lanes[1], lanes[2]};
}

// Maps the centre of an item to one bin per axis.
class Binning {
public:
  Binning(Point4 lo, Vec3 scale) : lo_(lo), scale_(_mm_setr_ps(scale.x, scale.y, scale.z, 0))
  {
  }

  TUMBLE_INLINE void operator()(const Item &item, i32 bins[4]) const
  {
    const __m128 position = _mm_mul_ps(_mm_sub_ps(center_of(item), lo_), scale_);
    _mm_store_si128(reinterpret_cast<__m128i *>(bins), _mm_cvttps_epi32(position));
  }

private:
  __m128 lo_;
  __m128 scale_;
};
#else
using Point4 = Vec3;

// Times two.
inline Point4 center_of(const Item &item)
{
  const Aabb box = item.box().unpack();
  return box.lo + box.hi;
}

inline Point4 splat(f32 value)
{
  return Vec3::splat(value);
}

inline Point4 lower(Point4 a, Point4 b)
{
  return min(a, b);
}

inline Point4 upper(Point4 a, Point4 b)
{
  return max(a, b);
}

inline Vec3 to_vec3(Point4 point)
{
  return point;
}

// Maps the centre of an item to one bin per axis.
class Binning {
public:
  Binning(Point4 lo, Vec3 scale) : lo_(lo), scale_(scale)
  {
  }

  void operator()(const Item &item, i32 bins[4]) const
  {
    const Vec3 position = mul(center_of(item) - lo_, scale_);
    bins[0] = i32(position.x);
    bins[1] = i32(position.y);
    bins[2] = i32(position.z);
  }

private:
  Vec3 lo_;
  Vec3 scale_;
};
#endif

struct Range {
  i32 begin = 0;
  i32 end = 0;
  PackedBox box;

  i32 count() const
  {
    return end - begin;
  }
};

struct AxisBins {
  PackedBox boxes[bin_limit];
  i32 counts[bin_limit] = {};
};

struct Split {
  f32 cost = FLT_MAX;
  i32 axis = -1;
  // The last bin of the first half.
  i32 bin = 0;
  PackedBox first_box;
  PackedBox second_box;
};

class HierarchyBuilder {
public:
  HierarchyBuilder(Array<Item> &items, Array<WideNode> &nodes) : items_(items), nodes_(nodes)
  {
  }

  Range make_range(i32 begin, i32 end) const
  {
    Range range{begin, end, {}};
    for (i32 i = begin; i < end; i++) {
      range.box.add(items_[i].box());
    }
    return range;
  }

  // Returns the index of the node that covers the range.
  i32 build(const Range &range);

private:
  std::pair<Range, Range> split(const Range &range);
  i32 divide(const Range &range, Range (&parts)[8]);

  Array<Item> &items_;
  Array<WideNode> &nodes_;
};

// Updates `best` with the cheapest split along one axis by the surface area heuristic.
void find_split(const AxisBins &bins, i32 axis, i32 bin_count, i32 item_count, Split &best)
{
  PackedBox box_from[bin_limit];
  PackedBox box;
  for (i32 i = bin_count - 1; i > 0; i--) {
    box.add(bins.boxes[i]);
    box_from[i] = box;
  }

  box = {};
  i32 count = 0;
  for (i32 i = 0; i + 1 < bin_count; i++) {
    box.add(bins.boxes[i]);
    count += bins.counts[i];
    if (bins.counts[i] == 0 || count == item_count) {
      continue;
    }

    const f32 cost = box.area() * f32(count) + box_from[i + 1].area() * f32(item_count - count);
    if (cost < best.cost) {
      best = {cost, axis, i, box, box_from[i + 1]};
    }
  }
}

std::pair<Range, Range> HierarchyBuilder::split(const Range &range)
{
  Point4 lowest = splat(FLT_MAX);
  Point4 highest = splat(-FLT_MAX);
  for (i32 i = range.begin; i < range.end; i++) {
    const Point4 center = center_of(items_[i]);
    lowest = lower(lowest, center);
    highest = upper(highest, center);
  }

  const Vec3 size = to_vec3(highest) - to_vec3(lowest);
  const i32 bin_count = std::min(bin_limit, range.count());
  const auto scale_along = [&](i32 axis) {
    return size[axis] > 0 ? f32(bin_count) * 0.9999f / size[axis] : 0.0f;
  };
  const Binning binning(lowest, {scale_along(0), scale_along(1), scale_along(2)});

  AxisBins bins[3];
  alignas(16) i32 item_bins[4];
  for (i32 i = range.begin; i < range.end; i++) {
    const Item &item = items_[i];
    binning(item, item_bins);
    for (i32 axis = 0; axis < 3; axis++) {
      const i32 bin = item_bins[axis];
      bins[axis].boxes[bin].add(item.box());
      bins[axis].counts[bin]++;
    }
  }

  Split best;
  for (i32 axis = 0; axis < 3; axis++) {
    if (size[axis] > 0) {
      find_split(bins[axis], axis, bin_count, range.count(), best);
    }
  }
  if (best.axis < 0) {
    const i32 middle = (range.begin + range.end) / 2;
    return {make_range(range.begin, middle), make_range(middle, range.end)};
  }

  // Partition without branches: which side an item goes to is not predictable.
  i32 middle = range.begin;
  for (i32 i = range.begin; i < range.end; i++) {
    const Item item = items_[i];
    binning(item, item_bins);
    items_[i] = items_[middle];
    items_[middle] = item;
    middle += item_bins[best.axis] <= best.bin;
  }
  return {Range{range.begin, middle, best.first_box}, Range{middle, range.end, best.second_box}};
}

// Splits the most expensive part again and again until there are eight or all are small. Returns their number.
i32 HierarchyBuilder::divide(const Range &range, Range (&parts)[8])
{
  parts[0] = range;
  i32 part_count = 1;
  while (part_count < 8) {
    i32 worst = -1;
    f32 worst_cost = -1;
    for (i32 i = 0; i < part_count; i++) {
      const f32 cost = parts[i].box.area() * f32(parts[i].count());
      if (parts[i].count() > leaf_size && cost > worst_cost) {
        worst_cost = cost;
        worst = i;
      }
    }
    if (worst < 0) {
      break;
    }

    const auto [first, second] = split(parts[worst]);
    parts[worst] = first;
    parts[part_count++] = second;
  }
  return part_count;
}

i32 HierarchyBuilder::build(const Range &range)
{
  Range parts[8];
  const i32 part_count = divide(range, parts);

  const i32 index = i32(nodes_.size());
  nodes_.emplace_back();
  WideNode node;
  for (i32 i = 0; i < 8; i++) {
    const bool is_used = i < part_count;
    const Aabb box = is_used ? parts[i].box.unpack() : Aabb{};
    for (i32 axis = 0; axis < 3; axis++) {
      node.lo[axis][i] = box.lo[axis];
      node.hi[axis][i] = box.hi[axis];
    }

    node.count[i] = 0;
    if (!is_used) {
      node.child[i] = WideNode::no_child;
    } else if (parts[i].count() <= leaf_size) {
      node.child[i] = ~parts[i].begin;
      node.count[i] = u8(parts[i].count());
    } else {
      node.child[i] = build(parts[i]);
    }
  }
  nodes_[index] = node;
  return index;
}

} // namespace

Array<i32> build_mesh_hierarchy(detail::MeshData &mesh)
{
  const i32 count = mesh.triangle_count();
  Array<Item> items(static_cast<std::size_t>(count));
  for (i32 i = 0; i < count; i++) {
    Vec3 corners[3];
    mesh.triangle(i, corners);
    items[i] = Item(triangle_bounds(corners), i);
  }

  mesh.nodes.clear();
  mesh.nodes.reserve(std::size_t(count) / 6 + 1);
  HierarchyBuilder builder(items, mesh.nodes);
  builder.build(builder.make_range(0, count));

  Array<i32> order(static_cast<std::size_t>(count));
  for (i32 i = 0; i < count; i++) {
    order[i] = items[i].triangle();
  }
  return order;
}

} // namespace tumble
