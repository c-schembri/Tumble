#pragma once

#include "contacts/round_contact.hpp"
#include "geometry/surface.hpp"

namespace tumble {

/// One triangle of a surface. Only its front collides.
struct Triangle {
  const Vec3 *corners;
  Vec3 normal;
  EdgeFlags active_edges;
  f32 cos_smooth;

  /// Whether a contact may keep a normal that points along `up`, from the surface to the other shape. Directions that
  /// lean over a smooth or concave edge belong to the neighbouring triangle.
  bool allows(Vec3 up) const
  {
    if (dot(up, normal) < 0) {
      return false;
    }

    bool leans_over_edge = false;
    for (i32 k = 0; k < 3; k++) {
      const Vec3 outward = normalize(cross(corners[(k + 1) % 3] - corners[k], normal));
      if (dot(up, outward) <= 0.02f) {
        continue;
      }
      if (active_edges & (1 << k)) {
        return true;
      }
      leans_over_edge = true;
    }
    return !leans_over_edge;
  }
};

/// Up to eight triangles of a surface.
struct TriangleBatch {
  // By corner, axis and lane.
  alignas(32) f32 corners[3][3][8];
  i32 index[8];
  EdgeFlags active_edges[8];
  i32 count = 0;

  void add(i32 triangle, const Vec3 (&triangle_corners)[3], EdgeFlags edges)
  {
    for (i32 k = 0; k < 3; k++) {
      for (i32 axis = 0; axis < 3; axis++) {
        corners[k][axis][count] = triangle_corners[k][axis];
      }
    }
    index[count] = triangle;
    active_edges[count] = edges;
    count++;
  }

  Vec3 corner(i32 k, i32 lane) const
  {
    return {corners[k][0][lane], corners[k][1][lane], corners[k][2][lane]};
  }
};

/// Where the core of a round shape comes closest to each triangle of a batch.
struct CoreDistances {
  // The lanes of the triangles within reach whose front looks at the core. Only these are filled in.
  u32 lanes;
  // 0 when the core passes through the triangle.
  alignas(32) f32 distance[8];
  alignas(32) f32 on_core[3][8];
  alignas(32) f32 on_triangle[3][8];
  alignas(32) f32 triangle_normal[3][8];
};

void find_core_distances(const RoundCore &core, const TriangleBatch &batch, f32 reach, CoreDistances &result);

/// Where a moving sphere first touches each triangle of a batch.
struct SphereHits {
  // The lanes of the triangles that are hit from the front. Only these are filled in.
  u32 lanes;
  // Of the motion.
  alignas(32) f32 fraction[8];
  alignas(32) f32 point[3][8];
  alignas(32) f32 triangle_normal[3][8];
};

/// Hits beyond `max_fraction` are left out. Spheres that already touch a triangle and approach it hit it at 0.
void sweep_sphere(
  Vec3 center,
  f32 radius,
  Vec3 motion,
  f32 max_fraction,
  const TriangleBatch &batch,
  SphereHits &result);

/// A box moved into the space of a surface.
struct OrientedBox {
  Vec3 center;
  // Unit vectors.
  Mat3 axes;
  Vec3 half_extents;

  OrientedBox(const Aabb &box, const Transform &pose)
      : center(pose * box.center()), axes(to_mat3(pose.rotation)), half_extents(box.half_extents())
  {
  }
};

/// Returns the lanes of the triangles that may come within `margin` of a convex shape inside of `box` and whose front
/// looks at `shape_center`. Stores the normals of all triangles.
u32 find_touched_triangles(
  const OrientedBox &box,
  Vec3 shape_center,
  const TriangleBatch &batch,
  f32 margin,
  f32 (&normals)[3][8]);

} // namespace tumble
