#include <tumble/detail/trigonometry.hpp>
#include <cmath>
#include <utility>

namespace tumble::detail {
namespace {

constexpr f64 half_pi = 1.57079632679489661923;

// Taylor series for angles of at most pi / 4.
f64 small_sine(f64 x)
{
  const f64 s = x * x;
  f64 sum = -1.0 / 39916800;
  sum = sum * s + 1.0 / 362880;
  sum = sum * s - 1.0 / 5040;
  sum = sum * s + 1.0 / 120;
  sum = sum * s - 1.0 / 6;
  return x + x * s * sum;
}

f64 small_cosine(f64 x)
{
  const f64 s = x * x;
  f64 sum = 1.0 / 479001600;
  sum = sum * s - 1.0 / 3628800;
  sum = sum * s + 1.0 / 40320;
  sum = sum * s - 1.0 / 720;
  sum = sum * s + 1.0 / 24;
  sum = sum * s - 0.5;
  return 1 + s * sum;
}

// Taylor series for a tangent of at most sqrt(2) - 1.
f64 small_arc_tangent(f64 x)
{
  const f64 s = x * x;
  f64 sum = 0;
  for (i32 n = 21; n >= 3; n -= 2) {
    const f64 sign = n % 4 == 1 ? 1.0 : -1.0;
    sum = (sum + sign / n) * s;
  }
  return x + x * sum;
}

} // namespace

SineCosine sine_cosine(f32 angle)
{
  // Subtract quarter turns until at most an eighth is left.
  const f64 quarter_turns = std::floor(f64(angle) / half_pi + 0.5);
  const f64 rest = f64(angle) - quarter_turns * half_pi;
  const f64 sine = small_sine(rest);
  const f64 cosine = small_cosine(rest);
  switch (i64(quarter_turns) & 3) {
  case 0:
    return {f32(sine), f32(cosine)};
  case 1:
    return {f32(cosine), f32(-sine)};
  case 2:
    return {f32(-sine), f32(-cosine)};
  default:
    return {f32(-cosine), f32(sine)};
  }
}

f32 arc_tangent(f32 y, f32 x)
{
  f64 small = std::fabs(f64(y));
  f64 large = std::fabs(f64(x));
  const bool is_steep = small > large;
  if (is_steep) {
    std::swap(small, large);
  }
  if (large == 0) {
    return 0;
  }

  constexpr f64 tangent_of_eighth_pi = 0.41421356237309504880;
  const f64 tangent = small / large;
  f64 angle = tangent > tangent_of_eighth_pi ? half_pi / 2 + small_arc_tangent((tangent - 1) / (tangent + 1))
                                             : small_arc_tangent(tangent);
  if (is_steep) {
    angle = half_pi - angle;
  }
  if (x < 0) {
    angle = 2 * half_pi - angle;
  }
  return f32(y < 0 ? -angle : angle);
}

f32 arc_sine(f32 sine)
{
  const f64 cosine = std::sqrt(1 - f64(sine) * f64(sine));
  return arc_tangent(sine, f32(cosine));
}

} // namespace tumble::detail
