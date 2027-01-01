#include "support.hpp"
#include <algorithm>

using namespace support;

TEST_CASE("The mass of a hull matches that of an equal box")
{
  const Vec3 half_extents{0.5f, 1, 2};
  const MassProperties box = Shape::box(half_extents).mass_properties(3);
  const MassProperties hull = box_hull(half_extents).mass_properties(3);
  CHECK(box.mass == near(hull.mass, 1e-3 * box.mass));
  for (i32 i = 0; i < 3; i++) {
    CHECK(box.inertia[i][i] == near(hull.inertia[i][i], 1e-3 * box.inertia[i][i]));
  }
}

TEST_CASE("The centre of mass of an asymmetric hull is the centroid of its volume")
{
  const Vec3 tetrahedron[] = {{0, 0, 0}, {4, 0, 0}, {0, 4, 0}, {0, 0, 4}};
  const Vec3 center = valid(Shape::hull(tetrahedron)).mass_properties(1).center;
  CHECK(center.x == near(1, 1e-4));
  CHECK(center.y == near(1, 1e-4));
  CHECK(center.z == near(1, 1e-4));
}

TEST_CASE("The mass of a torus mesh matches the formula")
{
  const MassProperties properties = torus(96, 48, 2, 0.5f).mass_properties(1);
  const f32 volume = 2 * pi * pi * 2 * 0.25f;
  CHECK(properties.mass == near(volume, 0.01 * volume));
  CHECK(properties.inertia.c1.y == near(volume * (4 + 0.75f * 0.25f), 0.02 * volume * 4));
}

TEST_CASE("The mass of a capsule matches numerical integration")
{
  const f32 radius = 0.5f;
  const f32 half_height = 0.8f;
  const MassProperties properties = Shape::capsule(radius, half_height).mass_properties(1);

  constexpr i32 samples = 120;
  const f64 width = 2.0 * radius / samples;
  const f64 height = 2.0 * (half_height + radius) / samples;
  const f64 sample_volume = width * width * height;
  f64 volume = 0;
  f64 inertia_across = 0;
  f64 inertia_along = 0;
  for (i32 i = 0; i < samples; i++) {
    for (i32 j = 0; j < samples; j++) {
      for (i32 k = 0; k < samples; k++) {
        const f64 x = -radius + width * (i + 0.5);
        const f64 y = -(half_height + radius) + height * (j + 0.5);
        const f64 z = -radius + width * (k + 0.5);
        const f64 above_segment = y - std::clamp(y, -f64(half_height), f64(half_height));
        const bool is_inside = x * x + z * z + above_segment * above_segment <= radius * radius;
        if (is_inside) {
          volume += sample_volume;
          inertia_across += sample_volume * (y * y + z * z);
          inertia_along += sample_volume * (x * x + z * z);
        }
      }
    }
  }
  CHECK(properties.mass == near(volume, 0.01 * volume));
  CHECK(properties.inertia.c0.x == near(inertia_across, 0.015 * inertia_across));
  CHECK(properties.inertia.c1.y == near(inertia_along, 0.015 * inertia_along));
}

TEST_CASE("Combined masses have products of inertia")
{
  const MassProperties sphere = Shape::sphere(1).mass_properties(1);
  const MassProperties dumbbell = combine(transformed(sphere, {{2, 2, 0}, {}}), transformed(sphere, {{-2, -2, 0}, {}}));
  CHECK(dumbbell.inertia.c0.y == near(-2 * 4 * sphere.mass, 1e-3 * sphere.mass));

  const Vec3 axis = normalize(Vec3{1, 1, 0});
  const f32 inertia_around_axis = dot(axis, dumbbell.inertia * axis);
  CHECK(inertia_around_axis == near(2 * 0.4f * sphere.mass, 1e-3 * sphere.mass));
}
