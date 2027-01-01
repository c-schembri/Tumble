#pragma once

// Included by core/simd.hpp, which picks the implementation.
#include <tumble/types.hpp>
#include <bit>
#include <cmath>
#include <cstring>

namespace tumble {

/// Eight floats in a plain array, with the meaning of the AVX2 version.
struct Float8 {
  f32 v[8];

  Float8() = default;

  TUMBLE_INLINE Float8(f32 value)
  {
    for (f32 &lane : v) {
      lane = value;
    }
  }

  static TUMBLE_INLINE Float8 load(const f32 *source)
  {
    Float8 result;
    std::memcpy(result.v, source, sizeof result.v);
    return result;
  }

  static TUMBLE_INLINE Float8 zero()
  {
    return Float8(0.0f);
  }

  TUMBLE_INLINE void store(f32 *target) const
  {
    std::memcpy(target, v, sizeof v);
  }
};

namespace detail {

TUMBLE_INLINE f32 lane_mask(bool value)
{
  return std::bit_cast<f32>(value ? 0xFFFFFFFFu : 0u);
}

TUMBLE_INLINE bool is_set(f32 mask)
{
  return std::bit_cast<u32>(mask) >> 31 != 0;
}

// Rounds once like the AVX2 version where the processor can, which makes the results the same.
TUMBLE_INLINE f32 multiply_add(f32 a, f32 b, f32 c)
{
#if defined(FP_FAST_FMAF) || defined(__FMA__) || defined(__aarch64__) || defined(_M_ARM64) || defined(__AVX2__)
  return std::fma(a, b, c);
#else
  return a * b + c;
#endif
}

template <class Operation>
TUMBLE_INLINE Float8 map(Float8 a, Float8 b, Float8 c, Operation operation)
{
  Float8 result;
  for (i32 i = 0; i < 8; i++) {
    result.v[i] = operation(a.v[i], b.v[i], c.v[i]);
  }
  return result;
}

template <class Operation>
TUMBLE_INLINE Float8 map(Float8 a, Float8 b, Operation operation)
{
  Float8 result;
  for (i32 i = 0; i < 8; i++) {
    result.v[i] = operation(a.v[i], b.v[i]);
  }
  return result;
}

} // namespace detail

TUMBLE_INLINE Float8 operator+(Float8 a, Float8 b)
{
  return detail::map(a, b, [](f32 x, f32 y) {
    return x + y;
  });
}

TUMBLE_INLINE Float8 operator-(Float8 a, Float8 b)
{
  return detail::map(a, b, [](f32 x, f32 y) {
    return x - y;
  });
}

TUMBLE_INLINE Float8 operator*(Float8 a, Float8 b)
{
  return detail::map(a, b, [](f32 x, f32 y) {
    return x * y;
  });
}

TUMBLE_INLINE Float8 operator/(Float8 a, Float8 b)
{
  return detail::map(a, b, [](f32 x, f32 y) {
    return x / y;
  });
}

TUMBLE_INLINE Float8 operator-(Float8 a)
{
  return detail::map(a, a, [](f32 x, f32) {
    return -x;
  });
}

TUMBLE_INLINE Float8 madd(Float8 a, Float8 b, Float8 c)
{
  return detail::map(a, b, c, [](f32 x, f32 y, f32 z) {
    return detail::multiply_add(x, y, z);
  });
}

TUMBLE_INLINE Float8 nmadd(Float8 a, Float8 b, Float8 c)
{
  return madd(-a, b, c);
}

TUMBLE_INLINE Float8 msub(Float8 a, Float8 b, Float8 c)
{
  return madd(a, b, -c);
}

TUMBLE_INLINE Float8 min(Float8 a, Float8 b)
{
  return detail::map(a, b, [](f32 x, f32 y) {
    return x < y ? x : y;
  });
}

TUMBLE_INLINE Float8 max(Float8 a, Float8 b)
{
  return detail::map(a, b, [](f32 x, f32 y) {
    return x > y ? x : y;
  });
}

TUMBLE_INLINE Float8 sqrt(Float8 a)
{
  return detail::map(a, a, [](f32 x, f32) {
    return std::sqrt(x);
  });
}

TUMBLE_INLINE Float8 abs(Float8 a)
{
  return detail::map(a, a, [](f32 x, f32) {
    return std::fabs(x);
  });
}

TUMBLE_INLINE Float8 round(Float8 a)
{
  return detail::map(a, a, [](f32 x, f32) {
    return std::nearbyint(x);
  });
}

TUMBLE_INLINE Float8 operator<(Float8 a, Float8 b)
{
  return detail::map(a, b, [](f32 x, f32 y) {
    return detail::lane_mask(x < y);
  });
}

TUMBLE_INLINE Float8 operator<=(Float8 a, Float8 b)
{
  return detail::map(a, b, [](f32 x, f32 y) {
    return detail::lane_mask(x <= y);
  });
}

TUMBLE_INLINE Float8 operator>(Float8 a, Float8 b)
{
  return b < a;
}

TUMBLE_INLINE Float8 operator>=(Float8 a, Float8 b)
{
  return b <= a;
}

TUMBLE_INLINE Float8 operator&(Float8 a, Float8 b)
{
  return detail::map(a, b, [](f32 x, f32 y) {
    return std::bit_cast<f32>(std::bit_cast<u32>(x) & std::bit_cast<u32>(y));
  });
}

TUMBLE_INLINE Float8 operator|(Float8 a, Float8 b)
{
  return detail::map(a, b, [](f32 x, f32 y) {
    return std::bit_cast<f32>(std::bit_cast<u32>(x) | std::bit_cast<u32>(y));
  });
}

TUMBLE_INLINE Float8 select(Float8 mask, Float8 a, Float8 b)
{
  Float8 result;
  for (i32 i = 0; i < 8; i++) {
    result.v[i] = detail::is_set(mask.v[i]) ? a.v[i] : b.v[i];
  }
  return result;
}

TUMBLE_INLINE i32 move_mask(Float8 a)
{
  i32 mask = 0;
  for (i32 i = 0; i < 8; i++) {
    mask |= i32(detail::is_set(a.v[i])) << i;
  }
  return mask;
}

} // namespace tumble
