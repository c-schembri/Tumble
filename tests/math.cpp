#include "support.hpp"

using namespace support;

TEST_CASE("Poses blend along the shortest way")
{
  const Quat start = Quat::axis_angle({0, 1, 0}, radians(10));
  const Quat end = Quat::axis_angle({0, 1, 0}, radians(50));
  const Quat middle = Quat::axis_angle({0, 1, 0}, radians(30));
  const Quat same_end{-end.x, -end.y, -end.z, -end.w};
  const auto angle_between = [](Quat a, Quat b) {
    return 2 * std::sqrt(length_squared((conjugate(a) * b).xyz()));
  };
  CHECK(angle_between(lerp(start, end, 0.5f), middle) < 1e-6f);
  CHECK(angle_between(lerp(start, same_end, 0.5f), middle) < 1e-6f);
  CHECK(angle_between(lerp(start, same_end, 0), start) < 1e-6f);
  CHECK(angle_between(lerp(start, same_end, 1), end) < 1e-6f);

  Random random;
  f64 worst_length = 0;
  for (i32 i = 0; i < 1000; i++) {
    const Quat q = lerp(random.rotation(), random.rotation(), random.unit());
    worst_length = std::max(worst_length, std::fabs(f64(length_squared(q.xyz()) + q.w * q.w) - 1));
  }
  CHECK(worst_length < 1e-6);

  const Transform pose = lerp(Transform{{0, 2, 0}, start}, Transform{{4, 0, 0}, same_end}, 0.5f);
  CHECK((pose.position == Vec3{2, 1, 0}));
  CHECK(angle_between(pose.rotation, middle) < 1e-6f);
}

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
