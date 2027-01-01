#include "support.hpp"

using namespace support;

TEST_CASE("Contacts report their beginning, their impact and their end once")
{
  World world({.sleeping = false});
  add_ground(world);
  Body ball = world.create_body({.position = {0, 2, 0}, .shape = Shape::sphere(0.5f)});
  std::size_t began_count = 0;
  std::size_t ended_count = 0;
  std::size_t hit_count = 0;
  const auto step = [&] {
    world.step(time_step);
    const Events &events = world.events();
    began_count += events.contacts_began.size();
    ended_count += events.contacts_ended.size();
    hit_count += events.hits.size();
    for (const HitEvent &hit : events.hits) {
      CHECK(hit.approach_speed == near(std::sqrt(2 * 9.81f * 1.5f), 0.3));
      CHECK(hit.point.y == near(0, 0.05));
    }
  };
  for (i32 i = 0; i < 120; i++) {
    step();
  }
  CHECK(began_count == 1);
  CHECK(ended_count == 0);
  CHECK(hit_count == 1);

  i32 touching_count = 0;
  const f32 weight_impulse = ball.mass() * 9.81f * time_step;
  world.for_each_contact(ball, [&](const ContactInfo &contact) {
    touching_count++;
    REQUIRE(contact.manifolds.size() == 1);
    CHECK(contact.manifolds[0].points[0].normal_impulse == near(weight_impulse, 0.05 * weight_impulse));
  });
  CHECK(touching_count == 1);

  ball.set_linear_velocity({0, 5, 0});
  for (i32 i = 0; i < 20; i++) {
    step();
  }
  CHECK(ended_count == 1);
}

TEST_CASE("Near misses report no contact")
{
  World world({.gravity = {}});
  add_ground(world);
  const Body ball = world.create_body(
    {.position = {-5, 0.51f, 0}, .shape = Shape::sphere(0.5f), .linear_velocity = {5, 0, 0}});
  for (i32 i = 0; i < 90; i++) {
    world.step(time_step);
    CHECK(world.events().contacts_began.empty());
  }
  CHECK(ball.position().y == near(0.51, 1e-3));
}

TEST_CASE("A bounce within one step still reports its contact")
{
  World world({.gravity = {}});
  add_ground(world);
  world.create_body(
    {.position = {20, 3, 0},
      .shape = Shape::sphere(0.5f),
      .material = {.restitution = 1},
      .linear_velocity = {0, -20, 0}});
  std::size_t began_count = 0;
  for (i32 i = 0; i < 30; i++) {
    world.step(time_step);
    began_count += world.events().contacts_began.size();
  }
  CHECK(began_count == 1);
}

TEST_CASE("Destroying a touching body reports the end of its contact")
{
  World world;
  add_ground(world);
  Body ball = world.create_body({.position = {0, 0.5f, 0}, .shape = Shape::sphere(0.5f)});
  simulate(world, 0.2f);
  ball.destroy();
  CHECK_FALSE(ball.is_valid());
  world.step(time_step);
  CHECK(world.events().contacts_ended.size() == 1);
}

TEST_CASE("Triggers report what enters and leaves without touching it")
{
  World world({.gravity = {}});
  const Body zone = world.create_static({.shape = Shape::box({1, 1, 1}), .trigger = true});
  const Body ball = world.create_body(
    {.position = {-4, 0, 0}, .shape = Shape::sphere(0.25f), .linear_velocity = {5, 0, 0}});
  std::size_t entered_count = 0;
  std::size_t exited_count = 0;
  for (i32 i = 0; i < 120; i++) {
    world.step(time_step);
    entered_count += world.events().triggers_entered.size();
    exited_count += world.events().triggers_exited.size();
    for (const TriggerEvent &event : world.events().triggers_entered) {
      CHECK((event.trigger.body() == zone));
      CHECK((event.other.body() == ball));
    }
  }
  CHECK(entered_count == 1);
  CHECK(exited_count == 1);
  CHECK(ball.linear_velocity().x == near(5, 1e-3));
}

TEST_CASE("Collision filters decide what collides, also when they change")
{
  World world;
  world.create_static({.position = {0, -1, 0}, .shape = Shape::box({10, 1, 10}), .filter = {.category = 2}});
  const Body filtered = world.create_body({.position = {0, 1, 0}, .shape = Shape::sphere(0.5f), .filter = {.mask = 1}});
  const Body resting = world.create_body({.position = {3, 1, 0}, .shape = Shape::sphere(0.5f)});
  simulate(world, 1);
  CHECK(filtered.position().y < 0);
  CHECK(resting.position().y == near(0.5, 0.02));

  resting.colliders()[0].set_filter({.category = 1, .mask = 1});
  simulate(world, 1);
  CHECK(resting.position().y < 0);
}

TEST_CASE("A pair filter can reject any pair")
{
  World world;
  add_ground(world);
  world.set_pair_filter([](const Collider &a, const Collider &b) {
    return !a.body().user_data() && !b.body().user_data();
  });
  i32 tag = 0;
  const Body ghost = world.create_body({.position = {0, 1, 0}, .shape = Shape::sphere(0.5f), .user_data = &tag});
  simulate(world, 1);
  CHECK(ghost.position().y < 0);
}

TEST_CASE("Moved bodies are reported until they sleep")
{
  World world;
  add_ground(world);
  Body box = world.create_body({.position = {0, 0.6f, 0}, .shape = Shape::box({0.5f, 0.5f, 0.5f})});
  const Body lift = world.create_body(
    {.type = BodyType::kinematic_body, .position = {9, 5, 0}, .shape = Shape::sphere(1), .linear_velocity = {0, 1, 0}});
  i32 fell_asleep_count = 0;
  for (i32 i = 0; i < 180; i++) {
    const bool was_awake = box.is_awake();
    world.step(time_step);
    const Events &events = world.events();
    const auto is_listed = [](std::span<const Body> bodies, const Body &body) {
      return std::find(bodies.begin(), bodies.end(), body) != bodies.end();
    };
    CHECK(is_listed(events.bodies_moved, lift));
    CHECK(is_listed(events.bodies_moved, box) == was_awake);
    CHECK(is_listed(events.bodies_fell_asleep, box) == (was_awake && !box.is_awake()));
    fell_asleep_count += i32(events.bodies_fell_asleep.size());
  }
  CHECK(fell_asleep_count == 1);

  box.apply_impulse({0, 1000, 0});
  world.step(time_step);
  CHECK(world.events().bodies_moved.size() == 2);
}
