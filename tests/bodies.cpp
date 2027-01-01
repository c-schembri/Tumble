#include "support.hpp"

using namespace support;

TEST_CASE("Moving a body by hand keeps its velocity")
{
  World world({.gravity = {}});
  Body body = world.create_body(
    {.colliders = {{.shape = Shape::sphere(0.5f), .local = {{1, 0, 0}, {}}}},
      .linear_velocity = {1, 0, 0},
      .angular_velocity = {0, 0, 3}});
  const Vec3 velocity = body.linear_velocity();
  body.set_transform({{100, 50, 0}, Quat::axis_angle({0, 1, 0}, 1)});
  CHECK((body.linear_velocity() == velocity));
  CHECK(body.position().x == near(100, 1e-4));
}

TEST_CASE("Locked axes don't move even when a body is hit")
{
  World world;
  add_ground(world);
  const Body box = world.create_body(
    {.position = {0, 3, 0},
      .shape = Shape::box({0.5f, 0.5f, 0.5f}),
      .linear_velocity = {2, 0, 0},
      .angular_velocity = {1, 1, 1},
      .locks = {.linear_z = true, .angular_x = true, .angular_y = true}});
  world.create_body({.position = {3, 1, 0.3f}, .shape = Shape::sphere(1)});
  simulate(world, 4);
  CHECK(box.position().z == near(0, 1e-4));
  CHECK(box.angular_velocity().x == 0);
  CHECK(box.angular_velocity().y == 0);
  CHECK(rotate(box.rotation(), {0, 0, 1}).z == near(1, 1e-4));
}

TEST_CASE("The mass of a body follows its colliders until it is overridden")
{
  World world;
  const Shape cube = Shape::box({0.5f, 0.5f, 0.5f});
  const Material material{.density = 2};
  Body body = world.create_body({.shape = cube, .material = material});
  CHECK(body.mass() == near(2, 1e-4));

  Collider second = body.add_collider({.shape = cube, .local = {{1, 0, 0}, {}}, .material = material});
  CHECK(body.mass() == near(4, 1e-4));
  CHECK(body.center_of_mass().x == near(0.5, 1e-4));
  CHECK(body.position().x == near(0, 1e-5));

  second.destroy();
  CHECK(body.mass() == near(2, 1e-4));

  body.set_mass(10);
  CHECK(body.mass_properties().inertia.c0.x == near(10.0f / 6, 1e-3));
  body.reset_mass_properties();
  CHECK(body.mass() == near(2, 1e-4));
}

TEST_CASE("Bodies can change their type and be disabled")
{
  World world;
  add_ground(world);
  Body ball = world.create_body({.type = BodyType::static_body, .position = {0, 3, 0}, .shape = Shape::sphere(0.5f)});
  simulate(world, 1);
  CHECK(ball.position().y == 3);

  ball.set_type(BodyType::dynamic_body);
  simulate(world, 0.25f);
  CHECK(ball.position().y < 3);

  ball.set_enabled(false);
  const Vec3 position = ball.position();
  simulate(world, 1);
  CHECK((ball.position() == position));
  CHECK_FALSE(world.raycast(Ray::between(position + Vec3{0, 2, 0}, position)));

  ball.set_enabled(true);
  simulate(world, 2);
  CHECK(ball.position().y == near(0.5, 0.02));
}

TEST_CASE("Disabled bodies can still be queried at their new pose")
{
  World world;
  Body ball = world.create_body({.shape = Shape::sphere(0.5f)});
  ball.set_enabled(false);
  ball.set_position({10, 0, 0});
  CHECK(ball.contains({10, 0, 0}));
  CHECK_FALSE(ball.contains({0, 0, 0}));
  CHECK(ball.colliders()[0].raycast(Ray::between({10, 5, 0}, {10, -5, 0})));

  ball.set_enabled(true);
  CHECK(ball.contains({10, 0, 0}));
  CHECK_FALSE(ball.contains({0, 0, 0}));
}

TEST_CASE("Handles of destroyed bodies stay invalid when their slot is reused")
{
  World world;
  Body destroyed = world.create_body({.shape = Shape::sphere(1)});
  const Collider collider = destroyed.colliders()[0];
  destroyed.destroy();
  CHECK_FALSE(destroyed);
  CHECK_FALSE(collider);

  const Body next = world.create_body({.shape = Shape::sphere(1)});
  CHECK(next.index() == destroyed.index());
  CHECK_FALSE((next == destroyed));
  CHECK_FALSE(destroyed);
}

TEST_CASE("A body starts with the velocity of its options, wherever its mass is")
{
  World world({.gravity = {}});
  const Shape ball = Shape::sphere(0.5f);
  const Vec3 velocity{1, 0, 0};
  const Vec3 spin{0, 0, 3};
  const ColliderOptions off_center{.shape = ball, .local = {{2, 0, 0}, {}}};
  const Body one = world.create_body(
    {.colliders = {off_center}, .linear_velocity = velocity, .angular_velocity = spin});
  const Body two = world.create_body(
    {.position = {0, 9, 0},
      .shape = ball,
      .colliders = {off_center},
      .linear_velocity = velocity,
      .angular_velocity = spin});
  for (const Body &body : {one, two}) {
    CHECK((body.linear_velocity() == velocity));
    CHECK((body.angular_velocity() == spin));
  }
  CHECK(one.center_of_mass().x == near(2, 1e-5));
  CHECK(two.center_of_mass().x == near(1, 1e-5));
}

TEST_CASE("Options describe the collider of a body")
{
  World world;
  const Body zone = world.create_static(
    {.position = {0, 2, 0},
      .shape = Shape::sphere(1),
      .material = {.friction = 0.25f},
      .filter = {.category = 4},
      .trigger = true});
  CHECK(zone.type() == BodyType::static_body);
  REQUIRE(zone.colliders().size() == 1);
  const Collider collider = zone.colliders()[0];
  CHECK(collider.material().friction == 0.25f);
  CHECK(collider.filter().category == 4);
  CHECK(collider.is_trigger());

  const Body pair = world.create_body({.shape = Shape::sphere(1), .colliders = {{.shape = Shape::box({1, 1, 1})}}});
  REQUIRE(pair.colliders().size() == 2);
  CHECK(pair.colliders()[0].shape().type() == ShapeType::sphere);
  CHECK(pair.colliders()[1].shape().type() == ShapeType::box);
  CHECK(world.create_body({}).colliders().empty());
}

TEST_CASE("Handles survive moving their world")
{
  World original;
  const Body ball = original.create_body({.position = {1, 2, 3}, .shape = Shape::sphere(1)});
  World moved = std::move(original);
  moved.step(time_step);
  CHECK(ball.is_valid());
  CHECK_FALSE(moved.debug_lines().empty());
}

TEST_CASE("User data holds ids and pointers")
{
  World world;
  i32 tile = 5;
  Body body = world.create_body({.shape = Shape::sphere(1), .user_data = 1ull << 40});
  CHECK(body.user_data().id() == 1ull << 40);
  CHECK_FALSE(body.colliders()[0].user_data());
  body.set_user_data(&tile);
  CHECK(body.user_data().pointer<i32>() == &tile);
  body.set_user_data({});
  CHECK_FALSE(body.user_data());
}

TEST_CASE("The motion of a body can be copied to another world")
{
  const auto fill = [](World &world) {
    add_ground(world);
    return world.create_body({.position = {0, 2, 0}, .shape = Shape::cone(0.5f, 0.5f)});
  };
  World server;
  World client;
  Body original = fill(server);
  Body copy = fill(client);
  original.set_angular_velocity({1, 2, 3});
  simulate(server, 0.4f);
  copy.set_motion(original.motion());
  CHECK(copy.linear_velocity() == original.linear_velocity());
  CHECK(copy.angular_velocity() == original.angular_velocity());
  CHECK(distance(copy.position(), original.position()) < 1e-6f);
  simulate(server, 0.1f);
  simulate(client, 0.1f);
  CHECK(distance(copy.position(), original.position()) < 1e-4f);
}
