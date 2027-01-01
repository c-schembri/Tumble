#pragma once

#include "contacts/manifold.hpp"
#include "geometry/gjk.hpp"
#include "geometry/hull.hpp"
#include <span>

namespace tumble {

/// The core of a sphere or capsule: one or two points, around which the shape extends by its radius.
struct RoundCore {
  Vec3 points[2];
  i32 count = 1;
  f32 radius = 0;

  RoundCore() = default;
  /// Means something only for spheres and capsules.
  RoundCore(const Shape &shape, const Transform &pose);

  Vec3 first() const
  {
    return points[0];
  }

  Vec3 last() const
  {
    return points[count - 1];
  }
};

LocalManifold collide_spheres(Vec3 center_b, f32 radius_a, f32 radius_b, f32 margin);
LocalManifold collide_sphere_capsule(const Shape &sphere, const Shape &capsule, const Transform &b_to_a, f32 margin);
LocalManifold collide_capsules(const Shape &a, const Shape &b, const Transform &b_to_a, f32 margin);

/// In the space of the box.
LocalManifold collide_sphere_box(Vec3 center, f32 radius, Vec3 half_extents, f32 margin);

/// In the space of the box, which B is.
LocalManifold collide_capsule_box(const RoundCore &capsule, Vec3 half_extents, f32 margin);

/// A flat polygon of a polyhedron or surface. The corners run counter-clockwise around the normal.
struct Face {
  Vec3 normal{};
  std::span<const Vec3> corners;
};

/// A sphere or capsule that lies on a face. Returns an empty manifold when its core is not above the face.
LocalManifold collide_core_face(const RoundCore &core, const Face &face, f32 margin);

/// The closest points of a core and another shape.
struct CoreContact {
  Vec3 on_core{};
  Vec3 on_other{};
  /// Unit vector from the core to the other shape.
  Vec3 normal{};
};

LocalManifold touch_core(const RoundCore &core, const CoreContact &contact);

/// A normal this close to a face normal counts as that face.
inline constexpr f32 cos_face_contact = 0.9998f;
/// Cores that come closer than this fraction of their radius count as penetrating.
inline constexpr f32 deep_core_distance = 1e-3f;

enum class HullKind : u8 {
  solid,
  /// Only the first face counts, and only its front side.
  triangle
};

/// A sphere or capsule against a polyhedron, in the space of the polyhedron. `cloud` holds its vertices.
LocalManifold collide_round_hull(
  const RoundCore &core,
  const HullView &hull,
  const PointCloud &cloud,
  HullKind kind,
  f32 margin);

} // namespace tumble
