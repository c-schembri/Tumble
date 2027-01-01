#include "support.hpp"

using namespace support;

static f32 gap_of(const Joint &joint)
{
  return distance(joint.anchor_a(), joint.anchor_b());
}

TEST_CASE("A pendulum swings with the right period and keeps its length")
{
  World world({.sleeping = false});
  const Body ball = world.create_body({.position = {0.2f, 0, 0}, .shape = Shape::sphere(0.05f)});
  const Joint joint = world.create_ball_joint({.a = ball, .anchor = {0, 1.98997f, 0}});
  Array<i32> crossings;
  f32 previous_x = ball.position().x;
  f32 worst_gap = 0;
  for (i32 i = 0; i < 1200; i++) {
    world.step(time_step);
    const f32 x = ball.position().x;
    if ((x > 0) != (previous_x > 0)) {
      crossings.push_back(i);
    }
    previous_x = x;
    worst_gap = std::max(worst_gap, gap_of(joint));
  }

  REQUIRE(crossings.size() > 1);
  if (crossings.size() <= 1) {
    return;
  }
  const f32 half_period = f32(crossings.back() - crossings.front()) * time_step / f32(crossings.size() - 1);
  CHECK(2 * half_period == near(2 * pi * std::sqrt(2 / 9.81f), 0.02));
  CHECK(worst_gap < 0.002f);

  const f32 weight = ball.mass() * 9.81f;
  CHECK(length(joint.reaction_force()) == near(weight, 0.1 * weight));
}

TEST_CASE("Hinges count full turns and obey their motor and limits")
{
  World world({.gravity = {}});
  Body arm = world.create_body({.position = {1, 0, 0}, .shape = Shape::box({1, 0.1f, 0.1f})});
  Joint hinge = world.create_hinge({.a = arm, .anchor = {}, .axis = {0, 0, 1}});

  // The world is body B, so the angle is measured from the moving body.
  hinge.set_motor(Motor{2, 1e6f});
  simulate(world, 10);
  CHECK(hinge.speed() == near(2, 0.01));
  CHECK(hinge.value() == near(20, 0.2));
  CHECK(arm.angular_velocity().z == near(-2, 0.01));

  hinge.set_motor(std::nullopt);
  hinge.set_limits(Range{19, 21});
  arm.set_angular_velocity({0, 0, -5});
  simulate(world, 3);
  CHECK(hinge.value() < 21.05f);
  CHECK(hinge.value() > 18.95f);
  CHECK(gap_of(hinge) < 0.002f);
}

TEST_CASE("Hinge motors never exceed their torque")
{
  World world({.gravity = {}});
  const Body box = world.create_body({.shape = Shape::box({0.5f, 0.5f, 0.5f})});
  world.create_hinge({.a = box, .anchor = {}, .axis = {0, 1, 0}, .motor = Motor{-100, 50}});
  simulate(world, 1);
  const f32 inertia = box.mass() / 6;
  CHECK(box.angular_velocity().y == near(50 / inertia, 0.02 * 50 / inertia));
}

TEST_CASE("Sliders move along their axis only, with limits and a spring")
{
  World world;
  Body box = world.create_body({.shape = Shape::box({0.2f, 0.2f, 0.2f})});
  // Gravity pulls the box down to its limit. With the world as B the value has the opposite sign.
  Joint slider = world.create_slider({.a = box, .anchor = {}, .axis = {0, 1, 0}, .limits = Range{0, 1.5f}});
  box.apply_impulse({30, 0, 10});
  simulate(world, 2);
  CHECK(box.position().y == near(-1.5, 0.02));
  CHECK(box.position().x == near(0, 0.01));
  CHECK(up_axis(box).y == near(1, 1e-3));

  slider.set_limits(std::nullopt);
  slider.set_spring(Spring{0, 2, 0.5f});
  simulate(world, 6);
  // A spring of frequency f sags by g / (2 pi f)^2.
  CHECK(box.position().y == near(-9.81f / (16 * pi * pi), 0.005));
}

TEST_CASE("Fixed joints hold a cantilever")
{
  World world({.sleeping = false});
  Body last = world.create_static({.shape = Shape::box({0.5f, 0.5f, 0.5f})});
  for (i32 i = 0; i < 4; i++) {
    const Body next = world.create_body({.position = {1 + f32(i), 0, 0}, .shape = Shape::box({0.5f, 0.2f, 0.2f})});
    world.create_fixed_joint({.a = last, .b = next, .anchor = {0.5f + f32(i), 0, 0}});
    last = next;
  }
  simulate(world, 5);
  CHECK(last.position().y == near(0, 0.15));
}

TEST_CASE("Ball joints stay within their cone and twist limits")
{
  World world({.gravity = {}});
  const Body base = world.create_body({.type = BodyType::static_body, .shape = Shape::sphere(0.1f)});
  Body arm = world.create_body({.position = {0, 1, 0}, .shape = Shape::box({0.1f, 0.5f, 0.1f})});
  const Joint joint = world.create_ball_joint(
    {.a = base,
      .b = arm,
      .anchor = {},
      .axis = {0, 1, 0},
      .cone_limit = radians(30),
      .twist_limit = Range{-0.5f, 0.5f}});
  f32 largest_cone = 0;
  f32 largest_twist = 0;
  for (i32 i = 0; i < 600; i++) {
    if (i % 60 == 0) {
      const Vec3 kick{std::sin(f32(i)), 0.3f, std::cos(f32(i))};
      arm.apply_angular_impulse(kick * (arm.mass() * 0.5f));
    }
    world.step(time_step);
    largest_cone = std::max(largest_cone, joint.value());
    const Quat rotation = arm.rotation();
    largest_twist = std::max(largest_twist, std::fabs(2 * std::atan2(rotation.y, rotation.w)));
  }
  CHECK(largest_cone < radians(34));
  CHECK(largest_cone > radians(28));
  CHECK(largest_twist < 0.6f);
}

TEST_CASE("Distance joints act as rods and ropes")
{
  World world({.sleeping = false});
  const Body on_rod = world.create_body({.position = {2, 0, 0}, .shape = Shape::sphere(0.2f)});
  world.create_distance_joint({.a = on_rod, .anchor_a = {2, 0, 0}, .anchor_b = {0, 0, 0}});
  const Body on_rope = world.create_body({.position = {1, 0, 5}, .shape = Shape::sphere(0.2f)});
  world.create_distance_joint({.a = on_rope, .anchor_a = {1, 0, 5}, .anchor_b = {0, 0, 5}, .limits = Range{0, 3}});
  f32 rod_error = 0;
  f32 longest_rope = 0;
  for (i32 i = 0; i < 300; i++) {
    world.step(time_step);
    rod_error = std::max(rod_error, std::fabs(length(on_rod.position()) - 2));
    longest_rope = std::max(longest_rope, distance(on_rope.position(), {0, 0, 5}));
  }
  CHECK(rod_error < 0.01f);
  CHECK(longest_rope < 3.03f);
  CHECK(longest_rope > 2.9f);
}

// Lets a 40 m chain fall from horizontal, so that it cracks like a whip. Returns the widest gap in any joint.
static f32 widest_gap_of_falling_chain(Quat link_rotation, i32 substeps)
{
  World world({.substeps = substeps, .sleeping = false});
  Body last;
  Array<Joint> joints;
  for (i32 i = 0; i < 40; i++) {
    const Body link = world.create_body(
      {.position = {0.5f + f32(i), 0, 0}, .rotation = link_rotation, .shape = Shape::capsule(0.1f, 0.35f)});
    const bool is_first = i == 0;
    const BallJointOptions options{
      .a = is_first ? link : last,
      .b = is_first ? Body{} : link,
      .anchor = {f32(i), 0, 0}};
    joints.push_back(world.create_ball_joint(options));
    last = link;
  }
  f32 widest = 0;
  for (i32 i = 0; i < 900; i++) {
    world.step(time_step);
    for (const Joint &joint : joints) {
      widest = std::max(widest, gap_of(joint));
    }
  }
  return widest;
}

TEST_CASE("A long chain stays together")
{
  const Quat along = Quat::axis_angle({0, 0, 1}, pi / 2);
  CHECK(widest_gap_of_falling_chain(along, 4) <= 0.15f);
  CHECK(widest_gap_of_falling_chain(along, 8) <= 0.1f);
}

TEST_CASE("A long chain of links that stand across it stays together")
{
  // These are a hundred times easier to spin around their own axis than their lever arms suggest.
  CHECK(widest_gap_of_falling_chain({}, 4) <= 0.15f);
  CHECK(widest_gap_of_falling_chain({}, 8) <= 0.1f);
}

TEST_CASE("Joined bodies collide again once their last joint is gone")
{
  World world({.gravity = {}});
  const Body a = world.create_body({.shape = Shape::sphere(0.5f)});
  const Body b = world.create_body({.position = {0.5f, 0, 0}, .shape = Shape::sphere(0.5f)});
  const DistanceJointOptions options{
    .a = a,
    .b = b,
    .anchor_a = {},
    .anchor_b = {0.5f, 0, 0},
    .limits = Range{0, 5},
    .collide_connected = false};
  Joint first = world.create_distance_joint(options);
  Joint second = world.create_distance_joint(options);
  simulate(world, 0.5f);
  CHECK(distance(a.position(), b.position()) == near(0.5, 1e-3));

  first.destroy();
  simulate(world, 0.5f);
  CHECK(distance(a.position(), b.position()) == near(0.5, 1e-3));

  second.destroy();
  simulate(world, 1);
  CHECK(distance(a.position(), b.position()) > 0.98f);
}
