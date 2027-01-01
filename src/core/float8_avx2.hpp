#pragma once

// Included by core/simd.hpp, which picks the implementation.
#include <tumble/types.hpp>
#include <immintrin.h>

namespace tumble {

/// Eight floats in an AVX register. Comparisons return masks for select(), operator& and move_mask().
struct Float8 {
  __m256 v;

  Float8() = default;

  TUMBLE_INLINE Float8(__m256 value) : v(value)
  {
  }

  TUMBLE_INLINE Float8(f32 value) : v(_mm256_set1_ps(value))
  {
  }

  static TUMBLE_INLINE Float8 load(const f32 *source)
  {
    return _mm256_loadu_ps(source);
  }

  static TUMBLE_INLINE Float8 zero()
  {
    return _mm256_setzero_ps();
  }

  TUMBLE_INLINE void store(f32 *target) const
  {
    _mm256_storeu_ps(target, v);
  }
};

TUMBLE_INLINE Float8 operator+(Float8 a, Float8 b)
{
  return _mm256_add_ps(a.v, b.v);
}

TUMBLE_INLINE Float8 operator-(Float8 a, Float8 b)
{
  return _mm256_sub_ps(a.v, b.v);
}

TUMBLE_INLINE Float8 operator*(Float8 a, Float8 b)
{
  return _mm256_mul_ps(a.v, b.v);
}

TUMBLE_INLINE Float8 operator/(Float8 a, Float8 b)
{
  return _mm256_div_ps(a.v, b.v);
}

TUMBLE_INLINE Float8 operator-(Float8 a)
{
  return _mm256_xor_ps(a.v, _mm256_set1_ps(-0.0f));
}

/// a * b + c
TUMBLE_INLINE Float8 madd(Float8 a, Float8 b, Float8 c)
{
  return _mm256_fmadd_ps(a.v, b.v, c.v);
}

/// c - a * b
TUMBLE_INLINE Float8 nmadd(Float8 a, Float8 b, Float8 c)
{
  return _mm256_fnmadd_ps(a.v, b.v, c.v);
}

/// a * b - c
TUMBLE_INLINE Float8 msub(Float8 a, Float8 b, Float8 c)
{
  return _mm256_fmsub_ps(a.v, b.v, c.v);
}

TUMBLE_INLINE Float8 min(Float8 a, Float8 b)
{
  return _mm256_min_ps(a.v, b.v);
}

TUMBLE_INLINE Float8 max(Float8 a, Float8 b)
{
  return _mm256_max_ps(a.v, b.v);
}

TUMBLE_INLINE Float8 sqrt(Float8 a)
{
  return _mm256_sqrt_ps(a.v);
}

TUMBLE_INLINE Float8 abs(Float8 a)
{
  return _mm256_andnot_ps(_mm256_set1_ps(-0.0f), a.v);
}

TUMBLE_INLINE Float8 round(Float8 a)
{
  return _mm256_round_ps(a.v, _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
}

TUMBLE_INLINE Float8 operator<(Float8 a, Float8 b)
{
  return _mm256_cmp_ps(a.v, b.v, _CMP_LT_OQ);
}

TUMBLE_INLINE Float8 operator<=(Float8 a, Float8 b)
{
  return _mm256_cmp_ps(a.v, b.v, _CMP_LE_OQ);
}

TUMBLE_INLINE Float8 operator>(Float8 a, Float8 b)
{
  return _mm256_cmp_ps(a.v, b.v, _CMP_GT_OQ);
}

TUMBLE_INLINE Float8 operator>=(Float8 a, Float8 b)
{
  return _mm256_cmp_ps(a.v, b.v, _CMP_GE_OQ);
}

TUMBLE_INLINE Float8 operator&(Float8 a, Float8 b)
{
  return _mm256_and_ps(a.v, b.v);
}

TUMBLE_INLINE Float8 operator|(Float8 a, Float8 b)
{
  return _mm256_or_ps(a.v, b.v);
}

/// mask ? a : b
TUMBLE_INLINE Float8 select(Float8 mask, Float8 a, Float8 b)
{
  return _mm256_blendv_ps(b.v, a.v, mask.v);
}

TUMBLE_INLINE i32 move_mask(Float8 a)
{
  return _mm256_movemask_ps(a.v);
}

/// Transposes eight rows of eight floats in place.
TUMBLE_INLINE void transpose8(__m256 rows[8])
{
  const __m256 t0 = _mm256_unpacklo_ps(rows[0], rows[1]);
  const __m256 t1 = _mm256_unpackhi_ps(rows[0], rows[1]);
  const __m256 t2 = _mm256_unpacklo_ps(rows[2], rows[3]);
  const __m256 t3 = _mm256_unpackhi_ps(rows[2], rows[3]);
  const __m256 t4 = _mm256_unpacklo_ps(rows[4], rows[5]);
  const __m256 t5 = _mm256_unpackhi_ps(rows[4], rows[5]);
  const __m256 t6 = _mm256_unpacklo_ps(rows[6], rows[7]);
  const __m256 t7 = _mm256_unpackhi_ps(rows[6], rows[7]);
  const __m256 s0 = _mm256_shuffle_ps(t0, t2, 0x44);
  const __m256 s1 = _mm256_shuffle_ps(t0, t2, 0xEE);
  const __m256 s2 = _mm256_shuffle_ps(t1, t3, 0x44);
  const __m256 s3 = _mm256_shuffle_ps(t1, t3, 0xEE);
  const __m256 s4 = _mm256_shuffle_ps(t4, t6, 0x44);
  const __m256 s5 = _mm256_shuffle_ps(t4, t6, 0xEE);
  const __m256 s6 = _mm256_shuffle_ps(t5, t7, 0x44);
  const __m256 s7 = _mm256_shuffle_ps(t5, t7, 0xEE);
  rows[0] = _mm256_permute2f128_ps(s0, s4, 0x20);
  rows[1] = _mm256_permute2f128_ps(s1, s5, 0x20);
  rows[2] = _mm256_permute2f128_ps(s2, s6, 0x20);
  rows[3] = _mm256_permute2f128_ps(s3, s7, 0x20);
  rows[4] = _mm256_permute2f128_ps(s0, s4, 0x31);
  rows[5] = _mm256_permute2f128_ps(s1, s5, 0x31);
  rows[6] = _mm256_permute2f128_ps(s2, s6, 0x31);
  rows[7] = _mm256_permute2f128_ps(s3, s7, 0x31);
}

} // namespace tumble
