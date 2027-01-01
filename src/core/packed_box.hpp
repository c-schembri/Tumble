#pragma once

#include "core/simd.hpp"

namespace tumble {

/// A box stored as its lower corner and its negated upper corner, so that joining boxes is a single minimum.
struct alignas(32) PackedBox {
  // Lanes 0 to 2: lower corner, lanes 4 to 6: negated upper corner.
  Float8 corners = Float8(FLT_MAX);

  PackedBox() = default;

  explicit PackedBox(const Aabb &box)
  {
    alignas(32) const f32 lanes[8] = {box.lo.x, box.lo.y, box.lo.z, 0, -box.hi.x, -box.hi.y, -box.hi.z, 0};
    corners = Float8::load(lanes);
  }

  TUMBLE_INLINE void add(const PackedBox &box)
  {
    corners = min(corners, box.corners);
  }

  /// Half the surface area.
  TUMBLE_INLINE f32 area() const
  {
#if TUMBLE_AVX2
    // The signs of the negated size cancel out in the products.
    const __m128 lower = _mm256_castps256_ps128(corners.v);
    const __m128 negated_upper = _mm256_extractf128_ps(corners.v, 1);
    const __m128 negated_size = _mm_add_ps(lower, negated_upper);
    const __m128 rotated = _mm_shuffle_ps(negated_size, negated_size, _MM_SHUFFLE(3, 0, 2, 1));
    return _mm_cvtss_f32(_mm_dp_ps(negated_size, rotated, 0x71));
#else
    const Aabb box = unpack();
    const Vec3 size = box.hi - box.lo;
    return size.x * size.y + size.y * size.z + size.z * size.x;
#endif
  }

  TUMBLE_INLINE Aabb unpack() const
  {
    alignas(32) f32 lanes[8];
    corners.store(lanes);
    return {{lanes[0], lanes[1], lanes[2]}, {-lanes[4], -lanes[5], -lanes[6]}};
  }
};

} // namespace tumble
