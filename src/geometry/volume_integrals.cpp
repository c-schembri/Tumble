#include "geometry/volume_integrals.hpp"

namespace tumble {

void VolumeIntegrals::add(f64 six_volumes, Double3 sum, Double3 a, Double3 b, Double3 c)
{
  const auto second_integral = [&](i32 i, i32 j) {
    return six_volumes / 120 * (sum[i] * sum[j] + a[i] * a[j] + b[i] * b[j] + c[i] * c[j]);
  };

  volume += six_volumes / 6;
  for (i32 axis = 0; axis < 3; axis++) {
    first[axis] += six_volumes * sum[axis] / 24;
  }
  second[0] += second_integral(0, 0);
  second[1] += second_integral(1, 1);
  second[2] += second_integral(2, 2);
  second[3] += second_integral(0, 1);
  second[4] += second_integral(0, 2);
  second[5] += second_integral(1, 2);
}

MassProperties VolumeIntegrals::mass_properties(Vec3 origin) const
{
  const f64 x = first[0] / volume;
  const f64 y = first[1] / volume;
  const f64 z = first[2] / volume;
  const f64 xx = second[0] - volume * x * x;
  const f64 yy = second[1] - volume * y * y;
  const f64 zz = second[2] - volume * z * z;
  const f32 xy = f32(second[3] - volume * x * y);
  const f32 xz = f32(second[4] - volume * x * z);
  const f32 yz = f32(second[5] - volume * y * z);

  MassProperties result;
  result.mass = f32(volume);
  result.center = origin + Vec3{f32(x), f32(y), f32(z)};
  result.inertia = {{f32(yy + zz), -xy, -xz}, {-xy, f32(xx + zz), -yz}, {-xz, -yz, f32(xx + yy)}};
  return result;
}

} // namespace tumble
