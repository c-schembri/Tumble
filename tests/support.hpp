#pragma once

#include <doctest/doctest.h>
#include <tumble>

namespace support {

using namespace tumble;

/// What a number should be: CHECK(x == near(5, 0.1)).
struct Near {
  f64 value;
  f64 tolerance;
};

inline Near near(f64 value, f64 tolerance)
{
  return {value, tolerance};
}

inline bool operator==(f64 actual, const Near &expected)
{
  return std::fabs(actual - expected.value) <= expected.tolerance;
}

/// A small generator that gives the same numbers on every platform.
class Random {
public:
  explicit Random(u64 seed = 0x853c49e6748fea9bull) : state_(seed)
  {
  }

  /// In [0, 1).
  f32 unit()
  {
    state_ = state_ * 6364136223846793005ull + 1442695040888963407ull;
    return f32((state_ >> 40) & 0xFFFFFF) / 16777216.0f;
  }

  f32 between(f32 min, f32 max)
  {
    return min + (max - min) * unit();
  }

  /// In [0, count).
  std::size_t index(std::size_t count)
  {
    return std::size_t(unit() * f32(count));
  }

  Vec3 direction();
  Quat rotation();

private:
  u64 state_;
};

/// The corners of a box.
Array<Vec3> box_corners(Vec3 half_extents);

/// A hull with the shape of a box.
Shape box_hull(Vec3 half_extents);

/// The shape of a Result that must hold one.
Shape valid(Result<Shape> shape);

/// A torus around the y axis made of triangles.
Shape torus(i32 rings, i32 segments, f32 major_radius, f32 minor_radius);

/// A square mesh of `cells` * `cells` * 2 triangles.
Shape grid_mesh(i32 cells, f32 size, f32 (*height)(f32 x, f32 z));
Shape flat_mesh(i32 cells, f32 size);

inline constexpr f32 time_step = 1.0f / 60;

/// A large static box with its top at y = 0.
Body add_ground(World &world, const Material &material = {});
void simulate(World &world, f32 seconds);
/// The y axis of a body in world space.
Vec3 up_axis(const Body &body);

} // namespace support

template <>
struct doctest::StringMaker<support::Near> {
  static String convert(const support::Near &expected)
  {
    return toString(expected.value) + " +- " + toString(expected.tolerance);
  }
};
