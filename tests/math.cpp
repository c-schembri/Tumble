#include "support.hpp"

using namespace support;

TEST_CASE("Tumble's trigonometry agrees with the standard library")
{
  f64 worst_sine = 0;
  f64 worst_angle = 0;
  for (i32 i = -200000; i <= 200000; i++) {
    const f32 angle = f32(i) * 1e-3f;
    const detail::SineCosine result = detail::sine_cosine(angle);
    worst_sine = std::max(worst_sine, std::fabs(result.sine - std::sin(f64(angle))));
    worst_sine = std::max(worst_sine, std::fabs(result.cosine - std::cos(f64(angle))));

    const f64 expected_angle = std::atan2(f64(result.sine), f64(result.cosine));
    worst_angle = std::max(worst_angle, std::fabs(detail::arc_tangent(result.sine, result.cosine) - expected_angle));
  }
  CHECK(worst_sine < 6e-8);
  CHECK(worst_angle < 2.5e-7);
  CHECK(detail::arc_tangent(0, 0) == 0);
  CHECK(detail::arc_sine(1) == near(pi / 2, 1e-6f));
  CHECK(detail::arc_sine(-0.5f) == near(-pi / 6, 1e-6f));
}
