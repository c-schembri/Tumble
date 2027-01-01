#pragma once

#include <tumble>
#include <vector>

// What the scenes are made of, independent of the engine.
namespace benchmarks {

using namespace tumble;

inline constexpr f32 time_step = 1 / 60.0f;

/// The same numbers on every run.
class Random {
public:
  f32 unit()
  {
    state_ ^= state_ << 13;
    state_ ^= state_ >> 7;
    state_ ^= state_ << 17;
    return f32(state_ >> 40) / f32(1 << 24);
  }

  f32 between(f32 min, f32 max)
  {
    return min + (max - min) * unit();
  }

  /// A point in a cube around the origin.
  Vec3 point(f32 half_extent)
  {
    return {between(-half_extent, half_extent), between(-half_extent, half_extent), between(-half_extent, half_extent)};
  }

  Quat rotation()
  {
    const Vec3 axis = point(1) + Vec3{0, 0.01f, 0};
    return Quat::axis_angle(axis, between(0, 6.28f));
  }

private:
  u64 state_ = 0x9E3779B97F4A7C15ull;
};

enum class ShapeKind : u8 {
  sphere,
  capsule,
  box,
  hull,
  mesh,
  height_field
};

inline constexpr ShapeKind convex_kinds[] = {ShapeKind::sphere, ShapeKind::capsule, ShapeKind::box, ShapeKind::hull};
inline constexpr ShapeKind all_kinds[] =
  {ShapeKind::sphere, ShapeKind::capsule, ShapeKind::box, ShapeKind::hull, ShapeKind::mesh, ShapeKind::height_field};

enum class JointKind : u8 {
  ball,
  ball_with_cone,
  hinge,
  driven_hinge,
  slider,
  driven_slider,
  fixed,
  distance
};

inline constexpr JointKind joint_kinds[] = {
  JointKind::ball,
  JointKind::ball_with_cone,
  JointKind::hinge,
  JointKind::driven_hinge,
  JointKind::slider,
  JointKind::driven_slider,
  JointKind::fixed,
  JointKind::distance};

const char *name_of(ShapeKind kind);
const char *name_of(JointKind kind);

/// How a body takes part in a scene.
struct BodySettings {
  Quat rotation{};
  BodyType type = BodyType::dynamic_body;
  f32 friction = 0.5f;
  bool trigger = false;
};

/// A wavy square surface, as triangles and as heights.
struct Surface {
  Surface(i32 cells, f32 cell_width, f32 amplitude);

  std::vector<Vec3> vertices;
  std::vector<u32> indices;
  std::vector<f32> heights;
  i32 samples_per_side;
  f32 cell_size;
};

/// Evenly spread points on a sphere.
std::vector<Vec3> sphere_points(i32 count, f32 radius);

} // namespace benchmarks
