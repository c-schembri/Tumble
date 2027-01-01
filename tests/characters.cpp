#include "support.hpp"

using namespace support;

namespace {

const CharacterOptions person{.radius = 0.3f, .height = 1.8f};
constexpr Vec3 gravity{0, -9.81f, 0};

struct Walk {
  Vec3 velocity;
  f32 seconds;
};

/// Walks at a steady horizontal velocity under gravity.
CharacterState walk(
  const World &world,
  CharacterState state,
  const Walk &walk,
  const CharacterOptions &options = person)
{
  for (i32 i = 0; i < i32(std::lround(walk.seconds / time_step)); i++) {
    const f32 falling = state.velocity.y + gravity.y * time_step;
    state.velocity = {walk.velocity.x, falling, walk.velocity.z};
    state = world.move_character(options, state, time_step);
  }
  return state;
}

CharacterState standing(const World &world, Vec3 position)
{
  return walk(world, {.position = position}, {{}, 1});
}

/// How deep the character overlaps anything.
f32 overlap_depth(const World &world, Vec3 position, const CharacterOptions &options)
{
  const Shape shape = Shape::capsule(options.radius, options.height * 0.5f - options.radius);
  const Transform pose{position + Vec3{0, options.height * 0.5f, 0}, {}};
  f32 deepest = 0;
  for (const Collider &collider : world.overlap(shape, pose, options.filter)) {
    for (const ContactManifold &manifold : collide(shape, pose, collider.shape(), collider.world_transform())) {
      for (i32 i = 0; i < manifold.point_count; i++) {
        deepest = std::max(deepest, -manifold.points[i].separation);
      }
    }
  }
  return deepest;
}

void add_box(World &world, Vec3 center, Vec3 half_extents, Quat rotation = {})
{
  world.create_static({.position = center, .rotation = rotation, .shape = Shape::box(half_extents)});
}

/// Stairs along +x that begin at x = 1.
void add_stairs(World &world, i32 count, f32 rise, f32 run)
{
  for (i32 i = 0; i < count; i++) {
    const f32 height = rise * f32(i + 1);
    add_box(world, {1 + run * (f32(i) + 0.5f), height * 0.5f, 0}, {run * 0.5f, height * 0.5f, 2});
  }
}

} // namespace

TEST_CASE("Characters fall and land")
{
  World world;
  add_ground(world);
  CharacterState state{.position = {0, 2, 0}};
  state = walk(world, state, {{}, 0.2f});
  CHECK_FALSE(state.on_ground);
  CHECK(state.velocity.y == near(-9.81 * 0.2, 0.01));

  state = walk(world, state, {{}, 1});
  CHECK(state.on_ground);
  CHECK(state.position.y == near(0, 1e-3));
  CHECK(state.velocity == Vec3{});
  CHECK(state.ground_normal.y == near(1, 1e-4));
  CHECK(state.ground.is_valid());
}

TEST_CASE("Characters walk at the speed they are given")
{
  World world;
  add_ground(world);
  const CharacterState state = walk(world, standing(world, {}), {{3, 0, -4}, 2});
  CHECK(state.position.x == near(6, 1e-3));
  CHECK(state.position.z == near(-8, 1e-3));
  CHECK(state.on_ground);
}

TEST_CASE("Characters slide along walls and stop in corners")
{
  World world;
  add_ground(world);
  add_box(world, {3, 1, 0}, {1, 1, 10});
  CharacterState state = walk(world, standing(world, {}), {{4, 0, 2}, 2});
  CHECK(state.position.x == near(1.7, 1e-3));
  CHECK(state.position.z == near(4, 0.01));
  CHECK(state.velocity.x == near(0, 1e-3));
  CHECK(state.velocity.z == near(2, 1e-3));
  CHECK(state.wall_normal.x == near(-1, 1e-3));

  add_box(world, {0, 1, 7}, {10, 1, 1});
  state = walk(world, state, {{4, 0, 4}, 2});
  CHECK(state.position.x == near(1.7, 2e-3));
  CHECK(state.position.z == near(5.7, 2e-3));
  CHECK(length(state.velocity) == near(0, 1e-2));
  CHECK(state.on_ground);
}

TEST_CASE("Characters climb stairs in both directions without leaving them")
{
  for (const f32 speed : {0.5f, 3.0f, 7.0f}) {
    CAPTURE(speed);
    World world;
    add_ground(world);
    add_stairs(world, 10, 0.25f, 0.3f);
    add_box(world, {14, 1.25f, 0}, {10, 1.25f, 2});
    CharacterState state = standing(world, {});
    const f32 seconds = 5 / speed;
    for (const f32 direction : {1.0f, -1.0f}) {
      i32 steps_in_air = 0;
      for (i32 i = 0; i < i32(seconds / time_step); i++) {
        state.velocity = {speed * direction, -1, 0};
        state = world.move_character(person, state, time_step);
        steps_in_air += state.on_ground ? 0 : 1;
      }
      CHECK(steps_in_air == 0);
      CHECK(state.position.y == near(direction > 0 ? 2.5 : 0, 2e-3));
      CHECK(state.position.x == near(direction > 0 ? 5 : 0, 0.2));
    }
  }
}

TEST_CASE("Characters don't climb what is higher than a step")
{
  World world;
  add_ground(world);
  add_box(world, {3, 0.25f, 0}, {1, 0.25f, 5});
  CharacterState state = walk(world, standing(world, {}), {{4, 0, 0}, 2});
  CHECK(state.position.x < 1.9f);
  CHECK(state.position.y == near(0, 1e-3));

  CharacterOptions tall_steps = person;
  tall_steps.step_height = 0.55f;
  state = walk(world, state, {{4, 0, 0}, 0.3f}, tall_steps);
  CHECK(state.position.x > 2);
  CHECK(state.position.y == near(0.5, 2e-3));
}

TEST_CASE("Characters climb stairs made of triangles")
{
  World world;
  Array<Vec3> vertices;
  Array<u32> indices;
  const auto add_quad = [&](Vec3 a, Vec3 b) {
    // From a to b, 4 m wide.
    const u32 first = u32(vertices.size());
    for (const Vec3 corner : {a, b}) {
      vertices.push_back({corner.x, corner.y, -2});
      vertices.push_back({corner.x, corner.y, 2});
    }
    for (const u32 index : {0u, 1u, 2u, 2u, 1u, 3u}) {
      indices.push_back(first + index);
    }
  };
  add_quad({-5, 0, 0}, {1, 0, 0});
  for (i32 i = 0; i < 8; i++) {
    const f32 x = 1 + 0.3f * f32(i);
    const f32 y = 0.2f * f32(i);
    add_quad({x, y, 0}, {x, y + 0.2f, 0});
    add_quad({x, y + 0.2f, 0}, {x + 0.3f, y + 0.2f, 0});
  }
  add_quad({3.4f, 1.6f, 0}, {20, 1.6f, 0});
  world.create_static({.shape = valid(Shape::mesh(vertices, indices))});
  CharacterState state = standing(world, {});
  CHECK(state.position.y == near(0, 1e-3));
  state = walk(world, state, {{3, 0, 0}, 2});
  CHECK(state.position.x == near(6, 0.2));
  CHECK(state.position.y == near(1.6, 2e-3));
  state = walk(world, state, {{-3, 0, 0}, 2});
  CHECK(state.position.x == near(0, 0.3));
  CHECK(state.position.y == near(0, 2e-3));
}

TEST_CASE("Slopes carry characters up to a limit")
{
  const auto climb = [](f32 degrees) {
    World world;
    add_ground(world);
    const Quat tilt = Quat::axis_angle({0, 0, 1}, radians(degrees));
    add_box(world, rotate(tilt, {10, -1, 0}), {12, 1, 5}, tilt);
    return walk(world, standing(world, {-1, 0, 0}), {{2, 0, 0}, 3});
  };
  const CharacterState gentle = climb(40);
  CHECK(gentle.position.x == near(5, 0.15));
  CHECK(gentle.position.y > 3.5f);
  CHECK(gentle.on_ground);
  CHECK(gentle.ground_normal.y == near(std::cos(radians(40)), 1e-3));

  const CharacterState steep = climb(50);
  CHECK(steep.position.x < 0.5f);
  CHECK(steep.position.y < 0.3f);
}

TEST_CASE("Characters stand still on slopes they can walk on and slide down others")
{
  for (const f32 degrees : {30.0f, 60.0f}) {
    World world;
    const Quat tilt = Quat::axis_angle({0, 0, 1}, radians(degrees));
    add_box(world, rotate(tilt, {0, -1, 0}), {50, 1, 5}, tilt);
    const CharacterState landed = walk(world, {.position = {0, 0.2f, 0}}, {{}, 0.5f});
    CharacterState later = landed;
    for (i32 i = 0; i < 60; i++) {
      later.velocity += gravity * time_step;
      later = world.move_character(person, later, time_step);
    }
    if (degrees < 45) {
      CHECK(later.position == landed.position);
      CHECK(later.on_ground);
    } else {
      CHECK(later.position.y < landed.position.y - 2);
      CHECK_FALSE(later.on_ground);
    }
  }
}

TEST_CASE("Ceilings stop characters that jump")
{
  World world;
  add_ground(world);
  add_box(world, {0, 3, 0}, {2, 1, 2});
  CharacterState state = standing(world, {});
  state.velocity = {0, 5, 0};
  bool has_hit_ceiling = false;
  f32 highest = 0;
  for (i32 i = 0; i < 60; i++) {
    state = world.move_character(person, state, time_step);
    has_hit_ceiling |= state.hit_ceiling;
    highest = std::max(highest, state.position.y);
    state.velocity += gravity * time_step;
  }
  CHECK(has_hit_ceiling);
  CHECK(highest == near(0.2, 1e-3));
  CHECK(state.on_ground);
}

TEST_CASE("Characters never pass through thin walls")
{
  World world;
  add_ground(world);
  const Shape sheet = flat_mesh(4, 20);
  world.create_static({.position = {5, 5, 0}, .rotation = Quat::axis_angle({0, 0, 1}, radians(90.0f)), .shape = sheet});
  for (const f32 speed : {5.0f, 60.0f, 400.0f}) {
    CAPTURE(speed);
    const CharacterState state = walk(world, standing(world, {}), {{speed, 0, 0}, 1});
    CHECK(state.position.x == near(4.7, 2e-3));
  }
}

TEST_CASE("Platforms carry characters")
{
  World world;
  const Body platform = world.create_body(
    {.type = BodyType::kinematic_body,
      .position = {0, -0.5f, 0},
      .shape = Shape::box({2, 0.5f, 2}),
      .linear_velocity = {2, 0.5f, 0}});
  CharacterState state = standing(world, {});
  for (i32 i = 0; i < 120; i++) {
    world.step(time_step);
    state.velocity = state.ground_velocity + gravity * time_step;
    state = world.move_character(person, state, time_step);
    REQUIRE(state.on_ground);
  }
  CHECK(state.ground.body() == platform);
  CHECK(state.position.x == near(4, 0.05));
  CHECK(state.position.y == near(1, 0.02));
}

TEST_CASE("Moving obstacles push characters away")
{
  World world;
  add_ground(world);
  const Body ram = world.create_body(
    {.type = BodyType::kinematic_body,
      .position = {-2, 1, 0},
      .shape = Shape::box({1, 0.9f, 2}),
      .linear_velocity = {4, 0, 0}});
  CharacterState state = standing(world, {});
  for (i32 i = 0; i < 60; i++) {
    world.step(time_step);
    state = walk(world, state, {{}, time_step});
    CHECK(state.on_ground);
  }
  CHECK(state.position.x == near(ram.position().x + 1.3, 1e-3));

  // Something that appears around a character lets go of it.
  add_box(world, state.position + Vec3{0, 1, 0.2f}, {3, 1, 0.3f});
  state = walk(world, state, {{}, 1});
  CHECK(overlap_depth(world, state.position, person) < 0.007f);
}

TEST_CASE("The seams of a surface don't slow characters down")
{
  World world;
  world.create_static({.shape = flat_mesh(40, 40)});
  Random random;
  for (i32 i = 0; i < 20; i++) {
    const Vec3 direction = normalize(mul(random.direction(), {1, 0, 1}));
    const CharacterState start = standing(world, {random.between(-5, 5), 0.1f, random.between(-5, 5)});
    const CharacterState state = walk(world, start, {direction * 5, 2});
    CHECK(length(state.position - start.position) == near(10, 2e-3));
    CHECK(state.position.y == near(0, 1e-3));
  }
}

TEST_CASE("Characters ignore triggers and filtered colliders")
{
  World world;
  add_ground(world);
  world.create_static({.position = {2, 1, 0}, .shape = Shape::box({1, 1, 1}), .trigger = true});
  world.create_static({.position = {4, 1, 0}, .shape = Shape::box({1, 1, 1}), .filter = {.category = 4}});
  CharacterOptions options = person;
  options.filter.mask = ~4u;
  const CharacterState state = walk(world, standing(world, {}), {{4, 0, 0}, 2}, options);
  CHECK(state.position.x == near(8, 1e-3));
}

TEST_CASE("Any direction can be up for a character")
{
  World world;
  world.create_static({.position = {1, 0, 0}, .shape = Shape::box({1, 50, 50})});
  world.create_static({.position = {0, 0, 4}, .shape = Shape::box({5, 5, 1})});
  CharacterOptions options = person;
  options.up = {-1, 0, 0};
  CharacterState state{.position = {-1, 0, 0}};
  for (i32 i = 0; i < 180; i++) {
    state.velocity = Vec3{state.velocity.x + 9.81f * time_step, 1, 2};
    state = world.move_character(options, state, time_step);
  }
  CHECK(state.on_ground);
  CHECK(state.position.x == near(0, 1e-3));
  CHECK(state.position.y == near(3, 0.01));
  CHECK(state.position.z == near(2.7, 2e-3));
}

TEST_CASE("Characters stay out of everything on rough ground")
{
  World world({.threads = 4});
  constexpr i32 side = 65;
  Array<f32> heights;
  for (i32 i = 0; i < side * side; i++) {
    const f32 x = f32(i % side);
    const f32 z = f32(i / side);
    heights.push_back(std::sin(x * 0.35f) * 1.5f + std::cos(z * 0.27f) * 2 + std::sin(x * 1.7f + z) * 0.3f);
  }
  const Shape terrain = valid(Shape::height_field({.columns = side, .rows = side, .heights = heights}));
  const Collider ground = world.create_static({.shape = terrain}).colliders()[0];
  Random random;
  for (i32 i = 0; i < 300; i++) {
    const Vec3 position{random.between(-28, 28), random.between(-2, 3), random.between(-28, 28)};
    const Vec3 size{random.between(0.2f, 1), random.between(0.2f, 1.5f), random.between(0.2f, 1)};
    const Quat rotation = random.rotation();
    switch (i % 4) {
    case 0:
      add_box(world, position, size, rotation);
      break;
    case 1:
      world.create_static({.position = position, .shape = Shape::capsule(size.x * 0.5f, 2)});
      break;
    case 2:
      world.create_static({.position = position, .rotation = rotation, .shape = box_hull(size)});
      break;
    default:
      world.create_static({.position = position, .rotation = rotation, .shape = torus(12, 8, 1 + size.x, 0.3f)});
      break;
    }
  }

  // Starts that overlap something are of no use.
  Array<CharacterState> states;
  while (states.size() < 100) {
    const Vec3 position{random.between(-26, 26), 6, random.between(-26, 26)};
    if (overlap_depth(world, position, person) == 0) {
      states.push_back({.position = position});
    }
  }
  Array<CharacterState> copies = states;
  Array<Vec3> directions(states.size());
  f32 deepest = 0;
  f32 distance = 0;
  for (i32 i = 0; i < 600; i++) {
    for (std::size_t k = 0; k < states.size(); k++) {
      if (i % 60 == 0) {
        directions[k] = mul(random.direction(), {1, 0, 1}) * 6;
      }
      // Turn back at the edge.
      Vec3 &direction = directions[k];
      const Vec3 position = states[k].position;
      direction.x = std::fabs(position.x) > 27 ? -std::copysign(5.0f, position.x) : direction.x;
      direction.z = std::fabs(position.z) > 27 ? -std::copysign(5.0f, position.z) : direction.z;
      const bool jumps = states[k].on_ground && random.unit() < 0.02f;
      const f32 vertical = jumps ? 5 : states[k].velocity.y + gravity.y * time_step;
      states[k].velocity = {direction.x, vertical, direction.z};
      copies[k] = world.move_character(person, states[k], time_step);
    }
    const Array<CharacterState> before = states;
    world.move_characters(person, states, time_step);
    for (std::size_t k = 0; k < states.size(); k++) {
      REQUIRE(states[k].position == copies[k].position);
      REQUIRE(states[k].velocity == copies[k].velocity);
      deepest = std::max(deepest, overlap_depth(world, states[k].position, person));
      distance += length(states[k].position - before[k].position);
      const Vec3 position = states[k].position;
      const auto below = ground.raycast({position + Vec3{0, 50, 0}, {0, -100, 0}});
      REQUIRE(below.has_value());
      REQUIRE(position.y > below->point.y - 0.01f);
    }
  }
  CHECK(deepest < 0.007f);
  // They don't get stuck either.
  CHECK(distance > 100 * 600 * time_step * 2);
}
