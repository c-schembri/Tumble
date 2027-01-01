#pragma once

#include <tumble/math.hpp>

namespace tumble {

/// A vector in double precision, for building geometry.
struct Double3 {
  f64 x = 0;
  f64 y = 0;
  f64 z = 0;

  Double3() = default;

  Double3(f64 x_value, f64 y_value, f64 z_value) : x(x_value), y(y_value), z(z_value)
  {
  }

  explicit Double3(Vec3 v) : x(v.x), y(v.y), z(v.z)
  {
  }

  f64 operator[](i32 axis) const
  {
    if (axis == 0) {
      return x;
    }
    return axis == 1 ? y : z;
  }

  /// Rounds to single precision.
  Vec3 rounded() const
  {
    return {f32(x), f32(y), f32(z)};
  }
};

inline Double3 operator+(Double3 a, Double3 b)
{
  return {a.x + b.x, a.y + b.y, a.z + b.z};
}

inline Double3 operator-(Double3 a, Double3 b)
{
  return {a.x - b.x, a.y - b.y, a.z - b.z};
}

inline Double3 operator*(Double3 a, f64 s)
{
  return {a.x * s, a.y * s, a.z * s};
}

inline f64 dot(Double3 a, Double3 b)
{
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Double3 cross(Double3 a, Double3 b)
{
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

} // namespace tumble
