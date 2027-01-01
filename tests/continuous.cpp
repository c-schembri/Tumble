#include "support.hpp"

using namespace support;

TEST_CASE("Fast bodies never pass through a wall")
{
  const Vec3 vertices[] = {{0, -5, -5}, {0, 5, -5}, {0, 5, 5}, {0, -5, 5}};
  // The triangles face -x.
  const u32 indices[] = {0, 2, 1, 0, 3, 2};
  const Shape walls[] = {Shape::box({0.1f, 5, 5}), valid(Shape::mesh(vertices, indices))};
  const Shape shapes[] =
    {Shape::sphere(0.1f), Shape::box({0.1f, 0.1f, 0.1f}), Shape::capsule(0.05f, 0.2f), Shape::cylinder(0.1f, 0.05f)};
  for (const Shape &wall : walls) {
    for (const Shape &shape : shapes) {
      for (const f32 speed : {20.0f, 50.0f, 300.0f, 2000.0f}) {
        World world({.gravity = {}});
        world.create_static({.shape = wall});
        const Body body = world.create_body(
          {.position = {-5.03f, 0.2f, 0.1f},
            .shape = shape,
            .linear_velocity = {speed, 0, 0},
            .angular_velocity = {3, 2, 9}});
        simulate(world, 1);
        CHECK(body.position().x < 0);
      }
    }
  }
}

TEST_CASE("Bullets hit moving bodies")
{
  World world({.gravity = {}});
  const Body target = world.create_body({.position = {0, 0, 0}, .shape = Shape::box({0.05f, 1, 1})});
  const Body bullet = world.create_body(
    {.position = {-5, 0, 0}, .shape = Shape::sphere(0.05f), .linear_velocity = {200, 0, 0}, .bullet = true});
  simulate(world, 0.5f);
  CHECK(bullet.position().x < target.position().x);
  CHECK(target.linear_velocity().x > 0.01f);
}
