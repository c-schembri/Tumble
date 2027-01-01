#pragma once

#include "geometry/gjk.hpp"

namespace tumble {

struct CastResult {
  bool hit = false;
  f32 fraction = 0;
  /// In the frame of A.
  Vec3 point{};
  /// Unit vector from A to B, zero when they overlapped from the start.
  Vec3 normal{};
};

/// Moves B by `motion` in the frame of A and finds when the rounded shapes come within `target` of each other.
CastResult cast_shape(
  const PointCloud &a,
  const PointCloud &b,
  const Transform &b_to_a,
  Vec3 motion,
  f32 max_fraction,
  f32 target);

/// The motion of a convex shape whose points are relative to its centre of mass.
struct Sweep {
  Vec3 start_center{};
  Vec3 end_center{};
  Quat start_rotation{};
  Quat end_rotation{};
  /// The farthest point from the centre of mass, including the rounding radius.
  f32 reach = 0;

  Transform at(f32 fraction) const;
};

struct ImpactResult {
  /// 1 when nothing is hit.
  f32 fraction = 1;
  f32 start_distance = 0;
};

/// The first fraction at which B, moving in the frame of A, comes within `target` of A.
ImpactResult time_of_impact(const PointCloud &a, const PointCloud &b, const Sweep &sweep, f32 max_fraction, f32 target);

} // namespace tumble
