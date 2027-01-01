#include "geometry/segment_box.hpp"
#include "geometry/wide_segments.hpp"
#include <algorithm>

namespace tumble {
namespace {

// Where the twelve edges of a box of half size 1 start, and which way they run. The last four lanes repeat the first.
alignas(32) constexpr f32 edge_starts[3][16] = {
  {-1, -1, -1, -1, -1, 1, -1, 1, -1, 1, -1, 1, -1, -1, -1, -1},
  {-1, 1, -1, 1, -1, -1, -1, -1, -1, -1, 1, 1, -1, 1, -1, 1},
  {-1, -1, 1, 1, -1, -1, 1, 1, -1, -1, -1, -1, -1, -1, 1, 1}};
alignas(32) constexpr f32 edge_directions[3][16] = {
  {2, 2, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0, 2, 2, 2, 2},
  {0, 0, 0, 0, 2, 2, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0},
  {0, 0, 0, 0, 0, 0, 0, 0, 2, 2, 2, 2, 0, 0, 0, 0}};

bool passes_through(Vec3 start, Vec3 end, Vec3 half_extents)
{
  f32 enter = 0;
  f32 exit = 1;
  for (i32 axis = 0; axis < 3; axis++) {
    const f32 from = start[axis];
    const f32 direction = end[axis] - from;
    const f32 limit = half_extents[axis];
    if (std::fabs(direction) < 1e-20f) {
      if (std::fabs(from) > limit) {
        return false;
      }
      continue;
    }
    const f32 a = (-limit - from) / direction;
    const f32 b = (limit - from) / direction;
    enter = std::max(enter, std::min(a, b));
    exit = std::min(exit, std::max(a, b));
  }
  return enter <= exit;
}

// Whether both points lie straight above the same face.
bool share_face(Vec3 a, Vec3 b, Vec3 half_extents)
{
  i32 outside_count = 0;
  for (i32 axis = 0; axis < 3; axis++) {
    const f32 limit = half_extents[axis];
    const bool a_is_inside = std::fabs(a[axis]) <= limit;
    const bool b_is_inside = std::fabs(b[axis]) <= limit;
    if (a_is_inside && b_is_inside) {
      continue;
    }
    if (a_is_inside || b_is_inside || (a[axis] > 0) != (b[axis] > 0)) {
      return false;
    }
    outside_count++;
  }
  return outside_count == 1;
}

} // namespace

SegmentBoxDistance segment_box_distance(Vec3 start, Vec3 end, Vec3 half_extents)
{
  // The closest points involve an end of the segment or an edge of the box.
  SegmentBoxDistance result;
  result.squared_distance = FLT_MAX;
  for (const Vec3 &point : {start, end}) {
    const Vec3 on_box = max(-half_extents, min(half_extents, point));
    const f32 squared_distance = length_squared(point - on_box);
    if (squared_distance < result.squared_distance) {
      result = {squared_distance, point, on_box};
    }
  }
  if (result.squared_distance == 0 || share_face(start, end, half_extents)) {
    return result;
  }
  if (passes_through(start, end, half_extents)) {
    return {};
  }

  const Vec3x8 starts(start);
  const Vec3x8 directions(end - start);
  ClosestPoints8 closest;
  for (i32 i = 0; i < 16; i += 8) {
    const auto load_edges = [&](const f32(&columns)[3][16]) {
      return Vec3x8(
        Float8::load(columns[0] + i) * Float8(half_extents.x),
        Float8::load(columns[1] + i) * Float8(half_extents.y),
        Float8::load(columns[2] + i) * Float8(half_extents.z));
    };
    closest.add_segments(starts, directions, load_edges(edge_starts), load_edges(edge_directions));
  }

  alignas(32) f32 squared_distances[8];
  alignas(32) f32 on_segment[3][8];
  alignas(32) f32 on_box[3][8];
  closest.squared_distance.store(squared_distances);
  closest.on_a.x.store(on_segment[0]);
  closest.on_a.y.store(on_segment[1]);
  closest.on_a.z.store(on_segment[2]);
  closest.on_b.x.store(on_box[0]);
  closest.on_b.y.store(on_box[1]);
  closest.on_b.z.store(on_box[2]);
  for (i32 lane = 0; lane < 8; lane++) {
    if (squared_distances[lane] < result.squared_distance) {
      result = {
        squared_distances[lane],
        {on_segment[0][lane], on_segment[1][lane], on_segment[2][lane]},
        {on_box[0][lane], on_box[1][lane], on_box[2][lane]}};
    }
  }
  return result;
}

} // namespace tumble
