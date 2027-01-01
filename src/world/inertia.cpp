#include "world/inertia.hpp"
#include "geometry/primitives.hpp"

namespace tumble {

Mat3 inverse(const Mat3 &m)
{
  const Vec3 a = cross(m.c1, m.c2);
  const Vec3 b = cross(m.c2, m.c0);
  const Vec3 c = cross(m.c0, m.c1);
  const f32 determinant = dot(m.c0, a);
  if (!(determinant > 0)) {
    return Mat3::zero();
  }
  return transpose(Mat3{a, b, c} * (1 / determinant));
}

bool is_usable_inertia(const Mat3 &inertia)
{
  const bool is_invertible = !(inverse(inertia).c0 == Vec3{});
  return is_invertible && inertia.c0.x > 0 && inertia.c1.y > 0 && inertia.c2.z > 0;
}

bool is_nearly_uniform(const Mat3 &inertia)
{
  const Vec3 diagonal{inertia.c0.x, inertia.c1.y, inertia.c2.z};
  const f32 largest = max_component(diagonal);
  const f32 smallest = min_component(diagonal);
  const f32 off_diagonal = max_component(abs(Vec3{inertia.c0.y, inertia.c0.z, inertia.c1.z}));
  return !(std::max(largest - smallest, off_diagonal) > 1e-3f * largest);
}

} // namespace tumble
