#pragma once

#include <tumble/body.hpp>
#include <tumble/detail/function.hpp>

namespace tumble {

/// Selects the colliders a query considers.
struct QueryFilter {
  /// Categories to consider.
  u32 mask = 0xFFFFFFFFu;
  bool include_triggers = false;
  /// Skips this body.
  Body ignore{};
  /// An optional extra test.
  detail::Function<bool(const Collider &)> accept{};
};

struct RayHit {
  Collider collider{};
  Vec3 point{};
  Vec3 normal{};
  f32 fraction = 0;
  /// Triangle of a mesh or height field, -1 for other shapes.
  i32 triangle = -1;
};

struct CastHit {
  Collider collider{};
  Vec3 point{};
  /// Surface normal of the collider that was hit.
  Vec3 normal{};
  f32 fraction = 0;
};

struct DebugLine {
  Vec3 a{};
  Vec3 b{};
  /// 0xRRGGBB
  u32 color = 0;
};

struct DebugOptions {
  bool shapes = true;
  bool bounds = false;
  bool contacts = true;
  bool joints = true;
  bool centers_of_mass = false;
  /// Draws only what touches this box: colliders and joints by their bounds, and meshes and height fields by the bounds
  /// of each triangle.
  std::optional<Aabb> region{};
  /// Categories of the colliders to draw. A contact is drawn when one of its colliders is.
  u32 mask = 0xFFFFFFFFu;
};

} // namespace tumble
