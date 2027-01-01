#pragma once

#include <tumble/shape.hpp>
#include "geometry/double3.hpp"

namespace tumble {

/// Integrals over the inside of a closed surface, summed from the signed tetrahedra between its triangles and the
/// origin.
struct VolumeIntegrals {
  f64 volume = 0;
  // Integrals of x, y, z.
  f64 first[3] = {};
  // Integrals of xx, yy, zz, xy, xz, yz.
  f64 second[6] = {};

  /// `six_volumes` is a . (b x c), and `sum` is a + b + c.
  void add(f64 six_volumes, Double3 sum, Double3 a, Double3 b, Double3 c);

  /// Mass properties for density 1 when the origin of the integrals is at `origin`.
  MassProperties mass_properties(Vec3 origin) const;
};

} // namespace tumble
