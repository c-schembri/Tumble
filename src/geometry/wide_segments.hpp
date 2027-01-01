#pragma once

#include "core/simd.hpp"

namespace tumble {

TUMBLE_INLINE Float8 clamp01(Float8 x)
{
  return min(max(x, Float8::zero()), Float8(1.0f));
}

/// Keeps the closest of several pairs of points in each lane.
struct ClosestPoints8 {
  Float8 squared_distance = Float8(FLT_MAX);
  Vec3x8 on_a{Vec3{}};
  Vec3x8 on_b{Vec3{}};

  TUMBLE_INLINE void add(const Vec3x8 &point_a, const Vec3x8 &point_b, Float8 is_valid)
  {
    const Vec3x8 offset = point_b - point_a;
    const Float8 squared = dot(offset, offset);
    const Float8 is_closer = is_valid & (squared < squared_distance);
    squared_distance = select(is_closer, squared, squared_distance);
    on_a = select(is_closer, point_a, on_a);
    on_b = select(is_closer, point_b, on_b);
  }

  TUMBLE_INLINE void add(const Vec3x8 &point_a, const Vec3x8 &point_b)
  {
    add(point_a, point_b, Float8::zero() <= Float8::zero());
  }

  /// A point A and the segments B.
  TUMBLE_INLINE void add_point_segment(const Vec3x8 &point, const Vec3x8 &start, const Vec3x8 &direction)
  {
    const Float8 t = clamp01(dot(direction, point - start) / dot(direction, direction));
    add(point, madd(direction, t, start));
  }

  /// Segments that are not points. See closest_points().
  TUMBLE_INLINE void add_segments(
    const Vec3x8 &start_a,
    const Vec3x8 &direction_a,
    const Vec3x8 &start_b,
    const Vec3x8 &direction_b)
  {
    const Vec3x8 offset = start_a - start_b;
    const Float8 aa = dot(direction_a, direction_a);
    const Float8 bb = dot(direction_b, direction_b);
    const Float8 ab = dot(direction_a, direction_b);
    const Float8 a_offset = dot(direction_a, offset);
    const Float8 b_offset = dot(direction_b, offset);
    const Float8 determinant = msub(aa, bb, ab * ab);
    const Float8 is_crossing = determinant > Float8(1e-9f) * aa * bb;
    const Float8 s = select(is_crossing, clamp01(msub(ab, b_offset, a_offset * bb) / determinant), Float8(0.5f));
    const Float8 t = clamp01(madd(ab, s, b_offset) / bb);
    // With t cut off, s has to follow.
    const Float8 followed = clamp01(msub(ab, t, a_offset) / aa);
    add(madd(direction_a, followed, start_a), madd(direction_b, t, start_b));
  }
};

} // namespace tumble
