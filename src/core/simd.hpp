#pragma once

#include <tumble/math.hpp>

#if defined(__AVX2__) && !defined(TUMBLE_FORCE_SCALAR)
#define TUMBLE_AVX2 1
#else
#define TUMBLE_AVX2 0
#endif

// Passing eight-wide values through real calls is slow, so nothing here may be left to the compiler's judgement.
#if defined(_MSC_VER)
#define TUMBLE_INLINE __forceinline
#else
#define TUMBLE_INLINE inline __attribute__((always_inline))
#endif

#if TUMBLE_AVX2
#include "core/float8_avx2.hpp"
#else
#include "core/float8_scalar.hpp"
#endif

namespace tumble {

/// Rounds up to whole groups of eight.
constexpr i32 pad8(i32 count)
{
  return (count + 7) & ~7;
}

/// Eight vectors, one in each lane.
struct Vec3x8 {
  Float8 x;
  Float8 y;
  Float8 z;

  Vec3x8() = default;

  TUMBLE_INLINE Vec3x8(Float8 x_lanes, Float8 y_lanes, Float8 z_lanes) : x(x_lanes), y(y_lanes), z(z_lanes)
  {
  }

  TUMBLE_INLINE Vec3x8(Vec3 value) : x(value.x), y(value.y), z(value.z)
  {
  }

  static TUMBLE_INLINE Vec3x8 zero()
  {
    return {Float8::zero(), Float8::zero(), Float8::zero()};
  }
};

TUMBLE_INLINE Vec3x8 operator+(Vec3x8 a, Vec3x8 b)
{
  return {a.x + b.x, a.y + b.y, a.z + b.z};
}

TUMBLE_INLINE Vec3x8 operator-(Vec3x8 a, Vec3x8 b)
{
  return {a.x - b.x, a.y - b.y, a.z - b.z};
}

TUMBLE_INLINE Vec3x8 operator*(Vec3x8 a, Float8 s)
{
  return {a.x * s, a.y * s, a.z * s};
}

TUMBLE_INLINE Float8 dot(Vec3x8 a, Vec3x8 b)
{
  return madd(a.x, b.x, madd(a.y, b.y, a.z * b.z));
}

TUMBLE_INLINE Vec3x8 cross(Vec3x8 a, Vec3x8 b)
{
  return {msub(a.y, b.z, a.z * b.y), msub(a.z, b.x, a.x * b.z), msub(a.x, b.y, a.y * b.x)};
}

/// a * s + b
TUMBLE_INLINE Vec3x8 madd(Vec3x8 a, Float8 s, Vec3x8 b)
{
  return {madd(a.x, s, b.x), madd(a.y, s, b.y), madd(a.z, s, b.z)};
}

/// b - a * s
TUMBLE_INLINE Vec3x8 nmadd(Vec3x8 a, Float8 s, Vec3x8 b)
{
  return {nmadd(a.x, s, b.x), nmadd(a.y, s, b.y), nmadd(a.z, s, b.z)};
}

TUMBLE_INLINE Vec3x8 select(Float8 mask, const Vec3x8 &a, const Vec3x8 &b)
{
  return {select(mask, a.x, b.x), select(mask, a.y, b.y), select(mask, a.z, b.z)};
}

/// Asks for `lines` cache lines starting at `address`. Large scenes don't fit into the caches, and their records are
/// visited in an order that the hardware cannot guess.
TUMBLE_INLINE void prefetch([[maybe_unused]] const void *address, [[maybe_unused]] i32 lines = 1)
{
#if TUMBLE_AVX2
  for (i32 i = 0; i < lines; i++) {
    _mm_prefetch(static_cast<const char *>(address) + i * 64, _MM_HINT_T0);
  }
#endif
}

} // namespace tumble
