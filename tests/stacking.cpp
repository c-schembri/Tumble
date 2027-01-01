#include "support.hpp"

using namespace support;

TEST_CASE("A stack of twenty boxes stays upright")
{
  World world({.sleeping = false});
  add_ground(world);
  Body top;
  for (i32 i = 0; i < 20; i++) {
    top = world.create_body({.position = {0, 0.5f + f32(i), 0}, .shape = Shape::box({0.5f, 0.5f, 0.5f})});
  }
  simulate(world, 20);
  CHECK(top.position().y == near(19.5, 0.15));
  CHECK(std::hypot(top.position().x, top.position().z) < 0.05f);
}

TEST_CASE("A pyramid keeps its shape and falls asleep")
{
  constexpr i32 row_count = 12;
  World world;
  add_ground(world);
  Array<Body> boxes;
  Array<Vec3> starts;
  for (i32 row = 0; row < row_count; row++) {
    const i32 column_count = row_count - row;
    for (i32 column = 0; column < column_count; column++) {
      const Vec3 position{(f32(column) - f32(column_count - 1) * 0.5f) * 1.05f, 0.5f + f32(row), 0};
      boxes.push_back(world.create_body({.position = position, .shape = Shape::box({0.5f, 0.5f, 0.5f})}));
      starts.push_back(position);
    }
  }
  simulate(world, 5);

  f32 farthest = 0;
  for (std::size_t i = 0; i < boxes.size(); i++) {
    farthest = std::max(farthest, distance(starts[i], boxes[i].position()));
  }
  CHECK(farthest < 0.1f);
  CHECK(world.stats().awake_bodies == 0);
}

TEST_CASE("A light box carries one that is a hundred times heavier")
{
  World world({.sleeping = false});
  add_ground(world);
  const Body light = world.create_body({.position = {0, 0.5f, 0}, .shape = Shape::box({0.5f, 0.5f, 0.5f})});
  const Body heavy = world.create_body(
    {.position = {0, 2, 0}, .shape = Shape::box({1, 1, 1}), .material = {.density = 12000}});
  simulate(world, 5);
  CHECK(light.position().y == near(0.5, 0.05));
  CHECK(heavy.position().y == near(2, 0.1));
}

TEST_CASE("Cubes of one centimetre stack with more substeps")
{
  // Gravity moves such a cube through a larger part of its size per substep.
  World world({.substeps = 8, .sleeping = false});
  add_ground(world);
  const f32 size = 0.005f;
  const auto resting_height = [&](i32 index) {
    return size + 2 * size * f32(index);
  };
  Array<Body> cubes;
  for (i32 i = 0; i < 5; i++) {
    cubes.push_back(
      world.create_body({.position = {0, resting_height(i), 0}, .shape = Shape::box({size, size, size})}));
  }
  simulate(world, 3);
  for (i32 i = 0; i < 5; i++) {
    CHECK(cubes[i].position().y == near(resting_height(i), 0.3 * size));
  }
}

TEST_CASE("Every convex shape comes to rest on every kind of ground")
{
  const Shape shapes[] = {
    Shape::sphere(0.5f),
    Shape::capsule(0.3f, 0.5f),
    Shape::box({0.5f, 0.4f, 0.3f}),
    Shape::cylinder(0.4f, 0.5f),
    Shape::cone(0.5f, 0.5f)};
  const Array<f32> heights(41 * 41, 0.0f);
  const Shape grounds[] = {
    Shape::box({20, 1, 20}),
    flat_mesh(40, 40),
    valid(Shape::height_field({.columns = 41, .rows = 41, .heights = heights}))};
  for (const Shape &ground : grounds) {
    World world;
    const f32 ground_height = ground.type() == ShapeType::box ? -1.0f : 0.0f;
    world.create_static({.position = {0, ground_height, 0}, .shape = ground});
    Array<Body> bodies;
    for (const Shape &shape : shapes) {
      const f32 index = f32(bodies.size());
      bodies.push_back(world.create_body(
        {.position = {index * 2 - 4.1f, 1.5f, 0.13f},
          .rotation = Quat::axis_angle({1, 2, 3}, index),
          .shape = shape,
          .angular_damping = 0.5f}));
    }
    simulate(world, 15);
    for (const Body &body : bodies) {
      CAPTURE(body.index());
      CHECK(body.bounds().lo.y == near(0, 0.012));
      CHECK(length(body.linear_velocity()) < 0.05f);
    }
  }
}

TEST_CASE("Shapes slide across the seams of a flat mesh without being deflected")
{
  const Shape ground = flat_mesh(60, 60);
  const Material ice{.friction = 0};
  const Shape shapes[] =
    {Shape::box({0.5f, 0.5f, 0.5f}), Shape::sphere(0.5f), Shape::capsule(0.3f, 0.4f), Shape::cylinder(0.5f, 0.5f)};
  for (const Shape &shape : shapes) {
    World world({.sleeping = false});
    world.create_static({.shape = ground, .material = ice});
    const bool is_capsule = shape.type() == ShapeType::capsule;
    const f32 height = is_capsule ? 0.7f : 0.5f;
    const Body body = world.create_body(
      {.position = {-25, height, 0.3f},
        .shape = shape,
        .material = ice,
        .linear_velocity = {10, 0, 0},
        .locks = {.angular_x = is_capsule, .angular_z = is_capsule}});
    f32 highest = 0;
    for (i32 i = 0; i < 270; i++) {
      world.step(time_step);
      highest = std::max(highest, body.position().y);
    }
    CHECK(body.linear_velocity().x == near(10, 0.01));
    CHECK(body.position().z == near(0.3, 0.02));
    CHECK(highest < height + 0.005f);
  }
}

TEST_CASE("Bodies that start inside each other separate gently")
{
  World world;
  add_ground(world);
  Array<Body> boxes;
  for (i32 i = 0; i < 8; i++) {
    const Vec3 position{0.01f * f32(i), 0.5f, 0.013f * f32(i * i % 5)};
    boxes.push_back(world.create_body({.position = position, .shape = Shape::box({0.5f, 0.5f, 0.5f})}));
  }
  f32 fastest = 0;
  for (i32 i = 0; i < 600; i++) {
    world.step(time_step);
    for (const Body &box : boxes) {
      fastest = std::max(fastest, length(box.linear_velocity()));
    }
  }
  CHECK(fastest < 12);
}
