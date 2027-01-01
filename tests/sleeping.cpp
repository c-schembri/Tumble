#include "support.hpp"

using namespace support;

TEST_CASE("Bodies that touch fall asleep and wake together")
{
  World world;
  Body ground = add_ground(world);
  Array<Body> boxes;
  for (i32 i = 0; i < 5; i++) {
    boxes.push_back(world.create_body({.position = {0, 0.5f + f32(i), 0}, .shape = Shape::box({0.5f, 0.5f, 0.5f})}));
  }
  simulate(world, 3);
  for (const Body &box : boxes) {
    CHECK_FALSE(box.is_awake());
  }

  boxes[0].wake();
  for (const Body &box : boxes) {
    CHECK(box.is_awake());
  }

  const Body top = boxes[4];
  simulate(world, 3);
  CHECK_FALSE(top.is_awake());
  boxes[0].destroy();
  CHECK(boxes[1].is_awake());
  simulate(world, 3);
  CHECK(top.position().y == near(3.5, 0.05));

  // Pulling the ground away wakes everything.
  CHECK_FALSE(top.is_awake());
  ground.destroy();
  CHECK(top.is_awake());
  simulate(world, 1);
  CHECK(top.position().y < 0);
}

TEST_CASE("A kinematic platform wakes and carries what stands on it")
{
  World world;
  Body platform = world.create_body(
    {.type = BodyType::kinematic_body, .position = {0, -0.5f, 0}, .shape = Shape::box({5, 0.5f, 5})});
  const Body box = world.create_body({.position = {0, 0.5f, 0}, .shape = Shape::box({0.5f, 0.5f, 0.5f})});
  simulate(world, 3);
  CHECK_FALSE(box.is_awake());

  for (i32 i = 1; i <= 120; i++) {
    platform.move_to({{f32(i) / 60, -0.5f, 0}, {}}, time_step);
    world.step(time_step);
  }
  CHECK(platform.position().x == near(2, 1e-3));
  CHECK(box.position().x == near(2, 0.15));
}
