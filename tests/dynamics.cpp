#include "support.hpp"

using namespace support;

TEST_CASE("Bodies fall freely")
{
  World world;
  const Body ball = world.create_body({.position = {0, 100, 0}, .shape = Shape::sphere(0.5f)});
  simulate(world, 2);
  CHECK(ball.position().y == near(100 - 0.5f * 9.81f * 4, 0.1));
  CHECK(ball.linear_velocity().y == near(-9.81f * 2, 0.01));
}

TEST_CASE("A body spinning around its middle axis flips and keeps its momentum")
{
  World world({.gravity = {}});
  const Body plate = world.create_body(
    {.shape = Shape::box({1.5f, 0.5f, 0.1f}), .angular_velocity = {0.01f, 5, 0.01f}});
  const auto momentum = [&] {
    const Vec3 local_velocity = inverse_rotate(plate.rotation(), plate.angular_velocity());
    return rotate(plate.rotation(), plate.mass_properties().inertia * local_velocity);
  };
  const auto energy = [&] {
    return dot(momentum(), plate.angular_velocity());
  };

  const Vec3 first_momentum = momentum();
  const f32 first_energy = energy();
  f32 lowest = 1;
  f32 momentum_error = 0;
  f32 energy_error = 0;
  for (i32 i = 0; i < 1200; i++) {
    world.step(time_step);
    lowest = std::min(lowest, up_axis(plate).y);
    momentum_error = std::max(momentum_error, length(momentum() - first_momentum) / length(first_momentum));
    energy_error = std::max(energy_error, std::fabs(energy() / first_energy - 1));
  }
  CHECK(lowest < -0.99f);
  CHECK(momentum_error < 1e-3f);
  CHECK(energy_error < 0.02f);
}

TEST_CASE("A dumbbell spins easily around its own axis")
{
  World world({.gravity = {}});
  const Material light{.density = 1};
  Body dumbbell = world.create_body(
    {.colliders = {
       {.shape = Shape::sphere(1), .local = {{2, 2, 0}, {}}, .material = light},
       {.shape = Shape::sphere(1), .local = {{-2, -2, 0}, {}}, .material = light}}});
  const f32 sphere_mass = 4.18879f;
  const f32 inertia = 2 * 0.4f * sphere_mass;
  const Vec3 axis{0.70710678f, 0.70710678f, 0};
  dumbbell.apply_torque(axis * (inertia / time_step));
  world.step(time_step);
  CHECK(length(dumbbell.angular_velocity()) == near(1, 1e-3));
}

TEST_CASE("Friction is equally strong in every direction")
{
  // Relative to the weight of the box, whose friction is 0.5.
  for (const f32 push : {0.47f, 0.53f}) {
    for (i32 i = 0; i < 8; i++) {
      const f32 angle = f32(i) * pi / 8;
      const Vec3 direction{std::cos(angle), 0, std::sin(angle)};
      World world({.sleeping = false});
      add_ground(world);
      Body box = world.create_body(
        {.position = {0, 0.25f, 0},
          .shape = Shape::box({1, 0.25f, 1}),
          .locks = {.angular_x = true, .angular_y = true, .angular_z = true}});
      simulate(world, 0.5f);
      for (i32 step = 0; step < 60; step++) {
        box.apply_force(direction * (push * box.mass() * 9.81f));
        world.step(time_step);
      }

      const f32 speed = length(box.linear_velocity());
      if (push < 0.5f) {
        CHECK(speed < 0.02f);
      } else {
        CHECK(speed == near((push - 0.5f) * 9.81f, 0.05));
      }
    }
  }
}

TEST_CASE("Friction stops a sliding box after the right distance")
{
  World world;
  add_ground(world);
  const Body box = world.create_body(
    {.position = {0, 0.5f, 0}, .shape = Shape::box({0.5f, 0.5f, 0.5f}), .linear_velocity = {5, 0, 0}});
  simulate(world, 3);
  CHECK(box.position().x == near(25 / (2 * 0.5f * 9.81f), 0.1));
}

TEST_CASE("A box on an incline holds or slides depending on its friction")
{
  const f32 slope = std::atan(0.5f);
  const Quat tilt = Quat::axis_angle({0, 0, 1}, slope);
  for (const f32 friction : {0.6f, 0.4f}) {
    World world({.sleeping = false});
    const Material material{.friction = friction};
    world.create_static(
      {.position = rotate(tilt, {0, -1, 0}), .rotation = tilt, .shape = Shape::box({50, 1, 50}), .material = material});
    const Body box = world.create_body(
      {.position = rotate(tilt, {0, 0.5f, 0}),
        .rotation = tilt,
        .shape = Shape::box({0.5f, 0.5f, 0.5f}),
        .material = material});
    const Vec3 start = box.position();
    simulate(world, 2);

    const f32 moved = distance(start, box.position());
    if (friction > 0.5f) {
      CHECK(moved < 0.01f);
    } else {
      const f32 acceleration = 9.81f * (std::sin(slope) - friction * std::cos(slope));
      CHECK(moved == near(0.5f * acceleration * 4, 0.05));
    }
  }
}

TEST_CASE("Friction against turning depends on the size of the contact area")
{
  World world({.sleeping = false});
  add_ground(world);
  const f32 size = 0.05f;
  Body box = world.create_body({.position = {0, size, 0}, .shape = Shape::box({size, size, size})});
  simulate(world, 0.5f);
  box.set_angular_velocity({0, 30, 0});
  i32 steps = 0;
  while (length(box.angular_velocity()) > 0.5f && steps < 600) {
    world.step(time_step);
    steps++;
  }

  // Under even pressure the mean lever arm of a square area is 0.765 times half its side.
  const f32 deceleration = 0.5f * 9.81f * 0.765f * size / (2.0f / 3 * size * size);
  CHECK(steps == near(30 / deceleration / time_step, 2));
}

TEST_CASE("Balls bounce as high as their restitution allows")
{
  for (const f32 restitution : {0.0f, 0.5f, 0.9f}) {
    World world({.sleeping = false});
    add_ground(world, {.restitution = 0});
    const Body ball = world.create_body(
      {.position = {0, 5.5f, 0}, .shape = Shape::sphere(0.5f), .material = {.restitution = restitution}});
    f32 peak = 0;
    bool has_bounced = false;
    for (i32 i = 0; i < 150; i++) {
      world.step(time_step);
      has_bounced = has_bounced || ball.linear_velocity().y > 0;
      if (has_bounced) {
        peak = std::max(peak, ball.position().y - 0.5f);
      }
    }
    CHECK(peak == near(5 * restitution * restitution, 0.35));
  }
}

TEST_CASE("An elastic hit passes the whole momentum on")
{
  World world({.gravity = {}});
  const Material steel{.friction = 0, .restitution = 1};
  const Body moving = world.create_body(
    {.shape = Shape::sphere(0.5f), .material = steel, .linear_velocity = {4, 0, 0}});
  const Body resting = world.create_body({.position = {3, 0, 0}, .shape = Shape::sphere(0.5f), .material = steel});
  simulate(world, 1);
  CHECK(moving.linear_velocity().x == near(0, 0.02));
  CHECK(resting.linear_velocity().x == near(4, 0.02));
}

TEST_CASE("A sliding sphere starts to roll at five sevenths of its speed")
{
  World world({.sleeping = false});
  add_ground(world);
  const Body ball = world.create_body(
    {.position = {0, 0.5f, 0}, .shape = Shape::sphere(0.5f), .linear_velocity = {5, 0, 0}});
  simulate(world, 3);
  CHECK(ball.linear_velocity().x == near(5 * 5.0f / 7, 0.05));
  CHECK(ball.angular_velocity().z == near(-ball.linear_velocity().x / 0.5f, 0.1));
}
