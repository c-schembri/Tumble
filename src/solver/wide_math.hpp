#pragma once

#include "core/simd.hpp"
#include "world/records.hpp"

// Math on eight values at a time, shared by the body, contact and joint solvers.
namespace tumble {

/// Eight symmetric matrices.
struct Symmetric3x8 {
  Float8 xx;
  Float8 yy;
  Float8 zz;
  Float8 xy;
  Float8 xz;
  Float8 yz;
};

/// Eight rotations.
struct Quatx8 {
  Vec3x8 v;
  Float8 w;
};

TUMBLE_INLINE f32 &lane(Float8 &lanes, i32 index)
{
  return reinterpret_cast<f32 *>(&lanes)[index];
}

TUMBLE_INLINE f32 lane(const Float8 &lanes, i32 index)
{
  return reinterpret_cast<const f32 *>(&lanes)[index];
}

TUMBLE_INLINE Vec3 get_lane(const Vec3x8 &lanes, i32 index)
{
  return {lane(lanes.x, index), lane(lanes.y, index), lane(lanes.z, index)};
}

TUMBLE_INLINE void set_lane(Vec3x8 &lanes, i32 index, Vec3 value)
{
  lane(lanes.x, index) = value.x;
  lane(lanes.y, index) = value.y;
  lane(lanes.z, index) = value.z;
}

TUMBLE_INLINE void set_lane(Symmetric3x8 &lanes, i32 index, const Symmetric3 &value)
{
  lane(lanes.xx, index) = value.xx;
  lane(lanes.yy, index) = value.yy;
  lane(lanes.zz, index) = value.zz;
  lane(lanes.xy, index) = value.xy;
  lane(lanes.xz, index) = value.xz;
  lane(lanes.yz, index) = value.yz;
}

TUMBLE_INLINE void set_lane(Quatx8 &lanes, i32 index, Quat value)
{
  lane(lanes.v.x, index) = value.x;
  lane(lanes.v.y, index) = value.y;
  lane(lanes.v.z, index) = value.z;
  lane(lanes.w, index) = value.w;
}

/// A comparison result that is true in the lanes whose bit is set.
TUMBLE_INLINE Float8 mask_of(u32 bits)
{
  alignas(32) f32 lanes[8];
  for (i32 i = 0; i < 8; i++) {
    lanes[i] = (bits >> i & 1) != 0 ? 1.0f : 0.0f;
  }
  return Float8::load(lanes) > Float8::zero();
}

/// Component-wise product.
TUMBLE_INLINE Vec3x8 mul(const Vec3x8 &a, const Vec3x8 &b)
{
  return {a.x * b.x, a.y * b.y, a.z * b.z};
}

TUMBLE_INLINE Vec3x8 normalize(const Vec3x8 &v, const Vec3x8 &fallback)
{
  const Float8 smallest(1e-24f);
  const Float8 squared_length = dot(v, v);
  const Vec3x8 normalized = v * (Float8(1.0f) / sqrt(max(squared_length, smallest)));
  return select(squared_length > smallest, normalized, fallback);
}

TUMBLE_INLINE Vec3x8 operator*(const Symmetric3x8 &m, const Vec3x8 &v)
{
  return {
    madd(m.xx, v.x, madd(m.xy, v.y, m.xz * v.z)),
    madd(m.xy, v.x, madd(m.yy, v.y, m.yz * v.z)),
    madd(m.xz, v.x, madd(m.yz, v.y, m.zz * v.z))};
}

TUMBLE_INLINE Symmetric3x8 operator+(const Symmetric3x8 &a, const Symmetric3x8 &b)
{
  return {a.xx + b.xx, a.yy + b.yy, a.zz + b.zz, a.xy + b.xy, a.xz + b.xz, a.yz + b.yz};
}

TUMBLE_INLINE Symmetric3x8 select(Float8 mask, const Symmetric3x8 &a, const Symmetric3x8 &b)
{
  return {
    select(mask, a.xx, b.xx),
    select(mask, a.yy, b.yy),
    select(mask, a.zz, b.zz),
    select(mask, a.xy, b.xy),
    select(mask, a.xz, b.xz),
    select(mask, a.yz, b.yz)};
}

/// 1 / x for positive x, else zero.
TUMBLE_INLINE Float8 invert(Float8 x)
{
  return select(x > Float8::zero(), Float8(1.0f) / max(x, Float8(1e-37f)), Float8::zero());
}

/// Returns zero for singular matrices.
TUMBLE_INLINE Symmetric3x8 inverse(const Symmetric3x8 &m)
{
  const Float8 c00 = msub(m.yy, m.zz, m.yz * m.yz);
  const Float8 c01 = msub(m.xz, m.yz, m.xy * m.zz);
  const Float8 c02 = msub(m.xy, m.yz, m.xz * m.yy);
  const Float8 determinant = madd(m.xx, c00, madd(m.xy, c01, m.xz * c02));
  const Float8 s = select(abs(determinant) > Float8(1e-37f), Float8(1.0f) / determinant, Float8::zero());
  return {
    c00 * s,
    msub(m.xx, m.zz, m.xz * m.xz) * s,
    msub(m.xx, m.yy, m.xy * m.xy) * s,
    c01 * s,
    c02 * s,
    msub(m.xy, m.xz, m.xx * m.yz) * s};
}

TUMBLE_INLINE Quatx8 conjugate(const Quatx8 &q)
{
  return {{-q.v.x, -q.v.y, -q.v.z}, q.w};
}

TUMBLE_INLINE Quatx8 operator*(const Quatx8 &a, const Quatx8 &b)
{
  return {madd(b.v, a.w, madd(a.v, b.w, cross(a.v, b.v))), msub(a.w, b.w, dot(a.v, b.v))};
}

TUMBLE_INLINE Vec3x8 rotate(const Quatx8 &q, const Vec3x8 &v)
{
  const Vec3x8 t = cross(q.v, v) * Float8(2.0f);
  return madd(t, q.w, v) + cross(q.v, t);
}

TUMBLE_INLINE Quatx8 normalize(const Quatx8 &q)
{
  const Float8 s = Float8(1.0f) / sqrt(max(madd(q.w, q.w, dot(q.v, q.v)), Float8(1e-30f)));
  return {q.v * s, q.w * s};
}

/// The rotated x axis, which is the first column of the rotation matrix.
TUMBLE_INLINE Vec3x8 axis_x(const Quatx8 &q)
{
  const Float8 two(2.0f);
  return {
    nmadd(two, madd(q.v.y, q.v.y, q.v.z * q.v.z), Float8(1.0f)),
    two * madd(q.v.x, q.v.y, q.v.z * q.w),
    two * msub(q.v.x, q.v.z, q.v.y * q.w)};
}

TUMBLE_INLINE Vec3x8 axis_y(const Quatx8 &q)
{
  const Float8 two(2.0f);
  return {
    two * msub(q.v.x, q.v.y, q.v.z * q.w),
    nmadd(two, madd(q.v.x, q.v.x, q.v.z * q.v.z), Float8(1.0f)),
    two * madd(q.v.y, q.v.z, q.v.x * q.w)};
}

TUMBLE_INLINE Vec3x8 axis_z(const Quatx8 &q)
{
  const Float8 two(2.0f);
  return {
    two * madd(q.v.x, q.v.z, q.v.y * q.w),
    two * msub(q.v.y, q.v.z, q.v.x * q.w),
    nmadd(two, madd(q.v.x, q.v.x, q.v.y * q.v.y), Float8(1.0f))};
}

/// R(q) m R(q)^T
TUMBLE_INLINE Symmetric3x8 rotate(const Quatx8 &q, const Symmetric3x8 &m)
{
  const Vec3x8 x = axis_x(q);
  const Vec3x8 y = axis_y(q);
  const Vec3x8 z = axis_z(q);
  const Vec3x8 row_0(x.x, y.x, z.x);
  const Vec3x8 row_1(x.y, y.y, z.y);
  const Vec3x8 row_2(x.z, y.z, z.z);
  const Vec3x8 m_0 = m * row_0;
  const Vec3x8 m_1 = m * row_1;
  const Vec3x8 m_2 = m * row_2;
  return {dot(row_0, m_0), dot(row_1, m_1), dot(row_2, m_2), dot(row_0, m_1), dot(row_0, m_2), dot(row_1, m_2)};
}

/// Rotation by |v| radians around v. A Taylor series that is accurate to 1e-6 up to two radians; a substep never turns
/// farther.
TUMBLE_INLINE Quatx8 rotation_vector(const Vec3x8 &v)
{
  const Float8 x = dot(v, v) * Float8(0.25f);

  Float8 sine = madd(Float8(1.0f / 362880), x, Float8(-1.0f / 5040));
  sine = madd(sine, x, Float8(1.0f / 120));
  sine = madd(sine, x, Float8(-1.0f / 6));
  sine = madd(sine, x, Float8(1.0f));

  Float8 cosine = madd(Float8(-1.0f / 3628800), x, Float8(1.0f / 40320));
  cosine = madd(cosine, x, Float8(-1.0f / 720));
  cosine = madd(cosine, x, Float8(1.0f / 24));
  cosine = madd(cosine, x, Float8(-0.5f));
  cosine = madd(cosine, x, Float8(1.0f));
  return {v * (sine * Float8(0.5f)), cosine};
}

/// The arctangent of the Cephes library.
TUMBLE_INLINE Float8 atan2(Float8 y, Float8 x)
{
  const Float8 zero = Float8::zero();
  const Float8 one(1.0f);
  const Float8 size_x = abs(x);
  const Float8 size_y = abs(y);

  // Reduce the argument to [-tan(pi / 8), tan(pi / 8)].
  const Float8 is_steep = size_y > size_x;
  const Float8 ratio = min(size_x, size_y) / max(max(size_x, size_y), Float8(1e-30f));
  const Float8 is_large = ratio > Float8(0.41421356f);
  const Float8 t = select(is_large, (ratio - one) / (ratio + one), ratio);

  const Float8 t2 = t * t;
  Float8 series = madd(Float8(8.05374449538e-2f), t2, Float8(-1.38776856032e-1f));
  series = madd(series, t2, Float8(1.99777106478e-1f));
  series = madd(series, t2, Float8(-3.33329491539e-1f));
  Float8 angle = madd(series * t2, t, t) + select(is_large, Float8(pi / 4), zero);

  angle = select(is_steep, Float8(pi / 2) - angle, angle);
  angle = select(x < zero, Float8(pi) - angle, angle);
  return select(y < zero, -angle, angle);
}

} // namespace tumble
