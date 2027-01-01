#include "geometry/shape_cast.hpp"
#include <algorithm>

namespace tumble {

// Both searches below are conservative advancement: move on by the distance that is certainly free, measure again.
CastResult cast_shape(
  const PointCloud &a,
  const PointCloud &b,
  const Transform &b_to_a,
  Vec3 motion,
  f32 max_fraction,
  f32 target)
{
  constexpr i32 iteration_limit = 64;
  const f32 radii = a.radius() + b.radius();
  GjkCache cache;
  CastResult result;
  f32 fraction = 0;
  for (i32 iteration = 0; iteration < iteration_limit; iteration++) {
    const GjkResult closest = gjk(a, b, {b_to_a.position + motion * fraction, b_to_a.rotation}, &cache);
    const f32 gap = closest.distance - radii;
    if (closest.distance == 0 || gap <= target * 1.1f) {
      result.hit = true;
      result.fraction = fraction;
      result.normal = closest.normal;
      result.point = closest.point_a + closest.normal * a.radius();
      return result;
    }

    const f32 closing_speed = -dot(closest.normal, motion);
    if (closing_speed <= 0) {
      return result;
    }
    fraction += (gap - target) / closing_speed;
    if (fraction > max_fraction) {
      return result;
    }
  }
  return result;
}

Transform Sweep::at(f32 fraction) const
{
  // Interpolate along the shorter arc.
  const Quat &a = start_rotation;
  const Quat &b = end_rotation;
  const bool opposite = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w < 0;
  const f32 s = opposite ? -fraction : fraction;
  const f32 r = 1 - fraction;
  const Quat blended{a.x * r + b.x * s, a.y * r + b.y * s, a.z * r + b.z * s, a.w * r + b.w * s};
  return {lerp(start_center, end_center, fraction), normalize(blended)};
}

ImpactResult time_of_impact(const PointCloud &a, const PointCloud &b, const Sweep &sweep, f32 max_fraction, f32 target)
{
  constexpr i32 iteration_limit = 48;
  const f32 radii = a.radius() + b.radius();
  const Quat turn = sweep.end_rotation * conjugate(sweep.start_rotation);
  const f32 angle = 2 * detail::arc_sine(std::min(1.0f, length(turn.xyz())));
  // The interpolation above doesn't turn at an even rate, hence the margin.
  const f32 turning_speed = angle * sweep.reach * 1.1f;
  const Vec3 motion = sweep.end_center - sweep.start_center;

  GjkCache cache;
  ImpactResult result;
  f32 fraction = 0;
  for (i32 iteration = 0; iteration < iteration_limit; iteration++) {
    const GjkResult closest = gjk(a, b, sweep.at(fraction), &cache);
    const f32 gap = closest.distance - radii;
    if (iteration == 0) {
      result.start_distance = gap;
    }
    if (gap <= target * 1.25f) {
      result.fraction = fraction;
      return result;
    }

    const f32 closing_speed = turning_speed - dot(closest.normal, motion);
    if (closing_speed <= 0) {
      return result;
    }
    fraction += (gap - target) / closing_speed;
    if (fraction >= max_fraction) {
      return result;
    }
  }
  result.fraction = fraction;
  return result;
}

} // namespace tumble
