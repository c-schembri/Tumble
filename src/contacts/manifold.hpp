#pragma once

#include <tumble/shape.hpp>

namespace tumble {

constexpr i32 manifold_limit = 4;

struct LocalPoint {
  /// Halfway between the two surfaces.
  Vec3 position{};
  f32 separation = 0;
  /// Stays the same while the same features touch.
  u32 id = 0;
};

/// Contact points in the space of one of the shapes.
struct LocalManifold {
  /// Unit vector from A to B.
  Vec3 normal{};
  i32 count = 0;
  LocalPoint points[4];

  void set_point(Vec3 contact_normal, Vec3 on_a, Vec3 on_b, u32 id);
  /// Keeps at most four points: the deepest one and those that span the largest area around it. `normal` must be set.
  void set_points(const LocalPoint *candidates, i32 candidate_count);
};

/// Combines the ids of the features that form a contact point.
inline u32 mix_ids(u32 a, u32 b, u32 c)
{
  const u32 hash = a * 0x9E3779B1u ^ (b * 0x85EBCA77u + 0x27D4EB2Fu) ^ (c * 0xC2B2AE3Du);
  return hash ^ (hash >> 15);
}

/// Remembers the axis that separated two polyhedra, which usually separates them again in the next step.
struct SeparatingAxis {
  enum class Kind : u8 {
    none,
    face_of_a,
    face_of_b,
    edges
  };

  Kind kind = Kind::none;
  // Indices of the faces or edges.
  u16 a = 0;
  u16 b = 0;
};

/// Contact between two convex shapes in the space of A. The type of `a` must not come after that of `b`.
LocalManifold collide_convex(
  const Shape &a,
  const Shape &b,
  const Transform &b_to_a,
  f32 margin,
  SeparatingAxis &last_axis);

/// Like the public function, but without allocating. Returns the number of manifolds.
i32 collide(
  const Shape &a,
  const Transform &pose_a,
  const Shape &b,
  const Transform &pose_b,
  f32 margin,
  ContactManifold (&manifolds)[manifold_limit]);

/// Contacts between a convex shape A and a surface B, in the space of the surface. Returns their number.
i32 collide_surface(
  const Shape &convex,
  const Shape &surface,
  const Transform &convex_to_surface,
  f32 margin,
  LocalManifold (&manifolds)[manifold_limit]);

} // namespace tumble
