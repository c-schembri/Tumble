#pragma once

#include <tumble/detail/trigonometry.hpp>
#include <tumble/types.hpp>
#include <cfloat>
#include <cmath>

namespace tumble {

inline constexpr f32 pi = 3.14159265358979323846f;

/// Converts degrees to radians.
constexpr f32 radians(f32 degrees)
{
  return degrees * (pi / 180.0f);
}

/// A point or direction in space.
struct Vec3 {
  f32 x = 0;
  f32 y = 0;
  f32 z = 0;

  /// A vector with all three components equal.
  static constexpr Vec3 splat(f32 value)
  {
    return {value, value, value};
  }

  constexpr f32 &operator[](i32 axis)
  {
    if (axis == 0) {
      return x;
    }
    return axis == 1 ? y : z;
  }

  constexpr f32 operator[](i32 axis) const
  {
    if (axis == 0) {
      return x;
    }
    return axis == 1 ? y : z;
  }

  constexpr Vec3 operator-() const
  {
    return {-x, -y, -z};
  }

  constexpr Vec3 &operator+=(Vec3 b)
  {
    x += b.x;
    y += b.y;
    z += b.z;
    return *this;
  }

  constexpr Vec3 &operator-=(Vec3 b)
  {
    x -= b.x;
    y -= b.y;
    z -= b.z;
    return *this;
  }

  constexpr Vec3 &operator*=(f32 s)
  {
    x *= s;
    y *= s;
    z *= s;
    return *this;
  }

  constexpr bool operator==(const Vec3 &) const = default;
};

constexpr Vec3 operator+(Vec3 a, Vec3 b)
{
  return {a.x + b.x, a.y + b.y, a.z + b.z};
}

constexpr Vec3 operator-(Vec3 a, Vec3 b)
{
  return {a.x - b.x, a.y - b.y, a.z - b.z};
}

constexpr Vec3 operator*(Vec3 a, f32 s)
{
  return {a.x * s, a.y * s, a.z * s};
}

constexpr Vec3 operator*(f32 s, Vec3 a)
{
  return {a.x * s, a.y * s, a.z * s};
}

constexpr Vec3 operator/(Vec3 a, f32 s)
{
  return a * (1.0f / s);
}

constexpr f32 dot(Vec3 a, Vec3 b)
{
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

constexpr Vec3 cross(Vec3 a, Vec3 b)
{
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

/// Component-wise product.
constexpr Vec3 mul(Vec3 a, Vec3 b)
{
  return {a.x * b.x, a.y * b.y, a.z * b.z};
}

constexpr Vec3 min(Vec3 a, Vec3 b)
{
  return {a.x < b.x ? a.x : b.x, a.y < b.y ? a.y : b.y, a.z < b.z ? a.z : b.z};
}

constexpr Vec3 max(Vec3 a, Vec3 b)
{
  return {a.x > b.x ? a.x : b.x, a.y > b.y ? a.y : b.y, a.z > b.z ? a.z : b.z};
}

constexpr Vec3 abs(Vec3 a)
{
  return {a.x < 0 ? -a.x : a.x, a.y < 0 ? -a.y : a.y, a.z < 0 ? -a.z : a.z};
}

constexpr Vec3 lerp(Vec3 a, Vec3 b, f32 t)
{
  return a + (b - a) * t;
}

constexpr f32 length_squared(Vec3 a)
{
  return dot(a, a);
}

inline f32 length(Vec3 a)
{
  return std::sqrt(dot(a, a));
}

inline f32 distance(Vec3 a, Vec3 b)
{
  return length(a - b);
}

/// Unit vector along `a`, or `fallback` when `a` is too short to have a direction.
inline Vec3 normalize(Vec3 a, Vec3 fallback = {0, 0, 0})
{
  // Rescale first so that very small and very large vectors neither underflow nor overflow.
  const Vec3 size = abs(a);
  const f32 larger = size.y < size.z ? size.z : size.y;
  const f32 largest = size.x < larger ? larger : size.x;
  const bool has_direction = largest > 1e-30f && largest < FLT_MAX;
  if (!has_direction) {
    return fallback;
  }

  a = a * (1.0f / largest);
  return a * (1.0f / std::sqrt(dot(a, a)));
}

inline bool is_finite(Vec3 a)
{
  return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z);
}

/// Any unit vector perpendicular to the unit vector `n`.
inline Vec3 perpendicular(Vec3 n)
{
  // Duff et al., "Building an Orthonormal Basis, Revisited".
  const f32 sign = std::copysign(1.0f, n.z);
  const f32 a = -1.0f / (sign + n.z);
  return {1.0f + sign * n.x * n.x * a, sign * n.x * n.y * a, -sign * n.x};
}

/// A rotation. It must have unit length when used as an orientation.
struct Quat {
  f32 x = 0;
  f32 y = 0;
  f32 z = 0;
  f32 w = 1;

  /// Rotation by `angle` radians around `axis`, which need not be normalized.
  static Quat axis_angle(Vec3 axis, f32 angle)
  {
    const auto [sine, cosine] = detail::sine_cosine(angle * 0.5f);
    const Vec3 v = normalize(axis) * sine;
    return {v.x, v.y, v.z, cosine};
  }

  /// Rotation by |v| radians around v.
  static Quat rotation_vector(Vec3 v)
  {
    const f32 angle_squared = dot(v, v);
    if (angle_squared < 1e-12f) {
      return {v.x * 0.5f, v.y * 0.5f, v.z * 0.5f, 1.0f};
    }

    const f32 angle = std::sqrt(angle_squared);
    const auto [sine, cosine] = detail::sine_cosine(angle * 0.5f);
    const f32 s = sine / angle;
    return {v.x * s, v.y * s, v.z * s, cosine};
  }

  /// Shortest rotation taking unit vector `from` to unit vector `to`.
  static Quat between(Vec3 from, Vec3 to)
  {
    const f32 cosine = dot(from, to);
    const bool opposite = cosine < -0.999999f;
    if (opposite) {
      const Vec3 axis = perpendicular(from);
      return {axis.x, axis.y, axis.z, 0.0f};
    }

    const Vec3 axis = cross(from, to);
    const f32 s = std::sqrt((1.0f + cosine) * 2.0f);
    return {axis.x / s, axis.y / s, axis.z / s, s * 0.5f};
  }

  constexpr Vec3 xyz() const
  {
    return {x, y, z};
  }

  constexpr bool operator==(const Quat &) const = default;
};

constexpr Quat conjugate(Quat q)
{
  return {-q.x, -q.y, -q.z, q.w};
}

constexpr Quat operator*(Quat a, Quat b)
{
  return {
    a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

constexpr Vec3 rotate(Quat q, Vec3 v)
{
  const Vec3 u{q.x, q.y, q.z};
  const Vec3 t = cross(u, v) * 2.0f;
  return v + t * q.w + cross(u, t);
}

/// Rotates `v` by the inverse of `q`.
constexpr Vec3 inverse_rotate(Quat q, Vec3 v)
{
  return rotate(conjugate(q), v);
}

inline Quat normalize(Quat q)
{
  const f32 length_squared = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  const bool has_length = length_squared > 1e-30f;
  if (!has_length) {
    return {};
  }

  const f32 s = 1.0f / std::sqrt(length_squared);
  return {q.x * s, q.y * s, q.z * s, q.w * s};
}

/// Blends two orientations along the shortest way. Not at a perfectly even speed, but the difference is invisible for
/// orientations as close as those of two steps.
inline Quat lerp(Quat a, Quat b, f32 t)
{
  // q and -q are the same rotation. Take the one that is closer to a.
  const f32 cosine = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
  const f32 sign = cosine < 0 ? -1.0f : 1.0f;
  return normalize(
    Quat{
      a.x + (b.x * sign - a.x) * t,
      a.y + (b.y * sign - a.y) * t,
      a.z + (b.z * sign - a.z) * t,
      a.w + (b.w * sign - a.w) * t});
}

/// A 3 x 3 matrix stored by columns.
struct Mat3 {
  Vec3 c0{1, 0, 0};
  Vec3 c1{0, 1, 0};
  Vec3 c2{0, 0, 1};

  static constexpr Mat3 diagonal(Vec3 d)
  {
    return {{d.x, 0, 0}, {0, d.y, 0}, {0, 0, d.z}};
  }

  static constexpr Mat3 zero()
  {
    return {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
  }

  constexpr Vec3 &operator[](i32 column)
  {
    if (column == 0) {
      return c0;
    }
    return column == 1 ? c1 : c2;
  }

  constexpr const Vec3 &operator[](i32 column) const
  {
    if (column == 0) {
      return c0;
    }
    return column == 1 ? c1 : c2;
  }
};

constexpr Vec3 operator*(const Mat3 &m, Vec3 v)
{
  return m.c0 * v.x + m.c1 * v.y + m.c2 * v.z;
}

constexpr Mat3 operator*(const Mat3 &a, const Mat3 &b)
{
  return {a * b.c0, a * b.c1, a * b.c2};
}

constexpr Mat3 operator+(const Mat3 &a, const Mat3 &b)
{
  return {a.c0 + b.c0, a.c1 + b.c1, a.c2 + b.c2};
}

constexpr Mat3 operator*(const Mat3 &a, f32 s)
{
  return {a.c0 * s, a.c1 * s, a.c2 * s};
}

constexpr Mat3 transpose(const Mat3 &m)
{
  return {{m.c0.x, m.c1.x, m.c2.x}, {m.c0.y, m.c1.y, m.c2.y}, {m.c0.z, m.c1.z, m.c2.z}};
}

/// transpose(m) * v
constexpr Vec3 transpose_mul(const Mat3 &m, Vec3 v)
{
  return {dot(m.c0, v), dot(m.c1, v), dot(m.c2, v)};
}

constexpr Mat3 to_mat3(Quat q)
{
  const f32 xx = q.x * q.x;
  const f32 yy = q.y * q.y;
  const f32 zz = q.z * q.z;
  const f32 xy = q.x * q.y;
  const f32 xz = q.x * q.z;
  const f32 yz = q.y * q.z;
  const f32 wx = q.w * q.x;
  const f32 wy = q.w * q.y;
  const f32 wz = q.w * q.z;
  return {
    {1 - 2 * (yy + zz), 2 * (xy + wz), 2 * (xz - wy)},
    {2 * (xy - wz), 1 - 2 * (xx + zz), 2 * (yz + wx)},
    {2 * (xz + wy), 2 * (yz - wx), 1 - 2 * (xx + yy)}};
}

/// Rigid transform: rotate by `rotation`, then translate by `position`.
struct Transform {
  Vec3 position;
  Quat rotation;
};

/// The pose between `a` at t = 0 and `b` at t = 1, for example to draw a body between two steps.
inline Transform lerp(const Transform &a, const Transform &b, f32 t)
{
  return {lerp(a.position, b.position, t), lerp(a.rotation, b.rotation, t)};
}

/// Maps a point from local to outer coordinates.
constexpr Vec3 operator*(const Transform &t, Vec3 p)
{
  return rotate(t.rotation, p) + t.position;
}

constexpr Transform operator*(const Transform &a, const Transform &b)
{
  return {a * b.position, a.rotation * b.rotation};
}

/// Maps a point from outer to local coordinates.
constexpr Vec3 inverse_transform(const Transform &t, Vec3 p)
{
  return inverse_rotate(t.rotation, p - t.position);
}

/// The transform that maps b-local coordinates into a-local coordinates.
constexpr Transform relative_to(const Transform &a, const Transform &b)
{
  const Quat inverse = conjugate(a.rotation);
  return {rotate(inverse, b.position - a.position), inverse * b.rotation};
}

/// An axis-aligned bounding box. Default constructed boxes are empty.
struct Aabb {
  Vec3 lo{FLT_MAX, FLT_MAX, FLT_MAX};
  Vec3 hi{-FLT_MAX, -FLT_MAX, -FLT_MAX};

  constexpr bool empty() const
  {
    return lo.x > hi.x;
  }

  constexpr Vec3 center() const
  {
    return (lo + hi) * 0.5f;
  }

  constexpr Vec3 half_extents() const
  {
    return (hi - lo) * 0.5f;
  }

  constexpr void add(Vec3 p)
  {
    lo = min(lo, p);
    hi = max(hi, p);
  }

  constexpr void add(const Aabb &b)
  {
    lo = min(lo, b.lo);
    hi = max(hi, b.hi);
  }

  constexpr bool contains(const Aabb &b) const
  {
    return lo.x <= b.lo.x && lo.y <= b.lo.y && lo.z <= b.lo.z && hi.x >= b.hi.x && hi.y >= b.hi.y && hi.z >= b.hi.z;
  }

  constexpr bool contains(Vec3 p) const
  {
    return lo.x <= p.x && lo.y <= p.y && lo.z <= p.z && hi.x >= p.x && hi.y >= p.y && hi.z >= p.z;
  }

  constexpr bool overlaps(const Aabb &b) const
  {
    return lo.x <= b.hi.x && lo.y <= b.hi.y && lo.z <= b.hi.z && hi.x >= b.lo.x && hi.y >= b.lo.y && hi.z >= b.lo.z;
  }

  constexpr Aabb expanded(f32 margin) const
  {
    return {lo - Vec3::splat(margin), hi + Vec3::splat(margin)};
  }
};

} // namespace tumble
