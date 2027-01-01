#pragma once

#include <tumble/math.hpp>
#include <algorithm>

namespace tumble {

inline f32 min_component(Vec3 v)
{
  return std::min(v.x, std::min(v.y, v.z));
}

inline f32 max_component(Vec3 v)
{
  return std::max(v.x, std::max(v.y, v.z));
}

/// The corner of a box on the positive side of each axis whose bit in `index` is set.
inline Vec3 box_corner(Vec3 half_extents, i32 index)
{
  const Vec3 h = half_extents;
  return {index & 1 ? h.x : -h.x, index & 2 ? h.y : -h.y, index & 4 ? h.z : -h.z};
}

inline Aabb triangle_bounds(const Vec3 corners[3])
{
  return {min(corners[0], min(corners[1], corners[2])), max(corners[0], max(corners[1], corners[2]))};
}

/// Bounds of `box` after moving it by `pose`.
inline Aabb transform_box(const Transform &pose, const Aabb &box)
{
  const Mat3 rotation = to_mat3(pose.rotation);
  const Vec3 center = rotation * box.center() + pose.position;
  const Vec3 half = box.half_extents();
  const Vec3 extents = abs(rotation.c0) * half.x + abs(rotation.c1) * half.y + abs(rotation.c2) * half.z;
  return {center - extents, center + extents};
}

struct Segment {
  Vec3 start{};
  /// From the start to the end.
  Vec3 direction{};
};

struct SegmentPoints {
  Vec3 on_a{};
  Vec3 on_b{};
};

/// Closest points of two segments, neither of which may be a point.
inline SegmentPoints closest_points(const Segment &a, const Segment &b)
{
  // Ericson, Real-Time Collision Detection, 5.1.9.
  const Vec3 offset = a.start - b.start;
  const f32 aa = dot(a.direction, a.direction);
  const f32 bb = dot(b.direction, b.direction);
  const f32 ab = dot(a.direction, b.direction);
  const f32 a_offset = dot(a.direction, offset);
  const f32 b_offset = dot(b.direction, offset);
  const f32 determinant = aa * bb - ab * ab;

  // Any point will do on parallel segments.
  f32 s = 0.5f;
  if (determinant > 1e-9f * aa * bb) {
    s = std::clamp((ab * b_offset - a_offset * bb) / determinant, 0.0f, 1.0f);
  }
  f32 t = (ab * s + b_offset) / bb;
  if (t < 0) {
    t = 0;
    s = std::clamp(-a_offset / aa, 0.0f, 1.0f);
  } else if (t > 1) {
    t = 1;
    s = std::clamp((ab - a_offset) / aa, 0.0f, 1.0f);
  }
  return {a.start + a.direction * s, b.start + b.direction * t};
}

} // namespace tumble
