#pragma once

#include <tumble/shape.hpp>
#include "core/simd.hpp"

namespace tumble {

/// A convex shape as a cloud of points with a rounding radius. Borrows the vertices of hulls and stores those of other
/// shapes.
class PointCloud {
public:
  /// Empty; call set() or set_points() before use.
  PointCloud() = default;
  explicit PointCloud(const Shape &convex_shape);

  PointCloud(const PointCloud &) = delete;
  PointCloud &operator=(const PointCloud &) = delete;

  /// Becomes empty when the shape is a surface.
  void set(const Shape &shape);
  /// Copies up to 8 points.
  void set_points(const Vec3 *points, i32 count, f32 radius);
  /// Borrows one array per coordinate, padded to a multiple of 8.
  void set_borrowed(const f32 *const coordinates[3], i32 count, f32 radius);

  i32 count() const
  {
    return count_;
  }

  f32 radius() const
  {
    return radius_;
  }

  Vec3 point(i32 index) const
  {
    return {coordinates_[0][index], coordinates_[1][index], coordinates_[2][index]};
  }

  /// The index of the point farthest along `direction`.
  i32 farthest_along(Vec3 direction) const;

private:
  const f32 *coordinates_[3] = {};
  i32 count_ = 0;
  f32 radius_ = 0;
  alignas(32) f32 storage_[3][8];
};

/// The points that ended the last run, which make a good start for the next one.
struct GjkCache {
  u8 count = 0;
  u8 a[4];
  u8 b[4];
};

struct GjkResult {
  /// Between the cores, which are the clouds without their radii. 0 when they overlap.
  f32 distance = 0;
  /// Closest points of the cores.
  Vec3 point_a{};
  Vec3 point_b{};
  /// Unit vector from A to B, valid when the distance is positive.
  Vec3 normal{};
};

/// Distance between the cores of two clouds in the frame of A, into which `b_to_a` maps B.
GjkResult gjk(const PointCloud &a, const PointCloud &b, const Transform &b_to_a, GjkCache *cache = nullptr);

} // namespace tumble
