#include "support.hpp"
#include <thread>

using namespace support;

// Five balls in a row along x, 2 m apart.
static Array<Body> add_row_of_balls(World &world)
{
  Array<Body> balls;
  for (i32 i = 0; i < 5; i++) {
    balls.push_back(world.create_body({.position = {f32(i) * 2, 0.5f, 0}, .shape = Shape::sphere(0.5f)}));
  }
  return balls;
}

TEST_CASE("Ray casts find the first or all colliders and obey their filter")
{
  World world;
  add_ground(world);
  const Array<Body> balls = add_row_of_balls(world);
  const Ray ray = Ray::between({-5, 0.5f, 0}, {20, 0.5f, 0});

  const auto hit = world.raycast(ray);
  REQUIRE(hit);
  if (hit) {
    CHECK((hit->collider.body() == balls[0]));
    CHECK(hit->point.x == near(-0.5, 1e-4));
    CHECK(hit->normal.x == near(-1, 1e-4));
  }
  CHECK(world.raycast_all(ray).size() == 5);

  const auto second_hit = world.raycast(ray, {.ignore = balls[0]});
  REQUIRE(second_hit);
  if (second_hit) {
    CHECK((second_hit->collider.body() == balls[1]));
  }
  CHECK_FALSE(world.raycast(ray, {.mask = 8}));
}

TEST_CASE("A ray is blocked exactly when it has a first hit")
{
  World world;
  Random random;
  const auto place = [&](f32 height) {
    return Vec3{random.between(-20, 20), random.between(-1, height), random.between(-20, 20)};
  };
  const Shape shapes[] =
    {Shape::sphere(0.5f), Shape::capsule(0.3f, 0.5f), Shape::box({0.5f, 0.3f, 0.4f}), Shape::cylinder(0.4f, 0.5f)};
  world.create_static({.shape = grid_mesh(20, 40, [](f32 x, f32 z) {
    return std::sin(x) * std::cos(z);
  })});
  for (i32 i = 0; i < 200; i++) {
    const BodyType type = i % 2 == 0 ? BodyType::static_body : BodyType::dynamic_body;
    const u32 category = i % 3 == 0 ? 2 : 1;
    world.create_body(
      {.type = type,
        .position = place(5),
        .rotation = random.rotation(),
        .shape = shapes[i % 4],
        .filter = {.category = category},
        .trigger = i % 5 == 0});
  }

  const Array<Body> bodies = world.bodies();
  i32 blocked_count = 0;
  i32 wrong_count = 0;
  for (i32 i = 0; i < 4000; i++) {
    const Ray ray = Ray::between(place(5), place(5));
    QueryFilter filter{
      .mask = u32(i % 4),
      .include_triggers = i % 3 == 0,
      .ignore = bodies[random.index(bodies.size())]};
    if (i % 5 == 0) {
      filter.accept = [](const Collider &collider) {
        return collider.index() % 2 == 0;
      };
    }
    const bool is_blocked = world.raycast_any(ray, filter);
    blocked_count += is_blocked;
    wrong_count += is_blocked != world.raycast(ray, filter).has_value();
  }
  CHECK(wrong_count == 0);
  CHECK(blocked_count > 500);
  CHECK(blocked_count < 3500);
}

TEST_CASE("Debug lines can be limited to a region and to categories")
{
  World world;
  const auto hills = [](f32 x, f32 z) {
    return std::sin(x) * std::cos(z);
  };
  const Shape ground = grid_mesh(40, 80, hills);
  Array<f32> heights;
  for (i32 i = 0; i < 41 * 41; i++) {
    heights.push_back(hills(f32(i % 41), f32(i / 41)));
  }
  const Shape field = valid(Shape::height_field({.columns = 41, .rows = 41, .heights = heights, .scale = {2, 1, 2}}));
  const Transform poses[] = {
    {{3, 0, 1}, Quat::axis_angle({1, 2, 3}, 0.7f)},
    {{-4, 1, 2}, Quat::axis_angle({0, 1, 0}, 2)}};
  const Shape *const surfaces[] = {&ground, &field};
  for (i32 i = 0; i < 2; i++) {
    world.create_static(
      {.position = poses[i].position, .rotation = poses[i].rotation, .shape = *surfaces[i], .filter = {.category = 2}});
  }
  const Body near_ball = world.create_body({.position = {0, 3, 0}, .shape = Shape::sphere(0.5f)});
  world.create_body({.position = {30, 3, 0}, .shape = Shape::sphere(0.5f)});
  const std::size_t lines_per_ball = 3 * 24;
  CHECK(world.debug_lines({.mask = 1}).size() == 2 * lines_per_ball);
  CHECK(world.debug_lines({.mask = 4}).empty());

  const Aabb region{{-5, -2, -5}, {5, 4, 5}};
  CHECK(world.debug_lines({.region = region, .mask = 1}).size() == lines_per_ball);
  CHECK(world.debug_lines({.region = Aabb{{-5, 20, -5}, {5, 24, 5}}, .mask = 1}).empty());

  // Every triangle that touches the region, and no other.
  std::size_t expected_count = 0;
  for (i32 i = 0; i < 2; i++) {
    for (i32 k = 0; k < surfaces[i]->triangle_count(); k++) {
      Vec3 corners[3];
      surfaces[i]->triangle(k, corners);
      Aabb bounds;
      for (const Vec3 corner : corners) {
        bounds.add(poses[i] * corner);
      }
      expected_count += bounds.overlaps(region) ? 3 : 0;
    }
  }
  const std::size_t surface_lines = world.debug_lines({.region = region, .mask = 2}).size();
  CHECK(surface_lines == expected_count);
  CHECK(surface_lines > 0);
  CHECK(surface_lines < world.debug_lines({.mask = 2}).size() / 10);

  // A region without an end in some directions.
  const Aabb endless{{-FLT_MAX, -FLT_MAX, -FLT_MAX}, {FLT_MAX, FLT_MAX, FLT_MAX}};
  CHECK(world.debug_lines({.region = endless}).size() == world.debug_lines().size());

  const Body far_ball = world.create_body({.position = {100, 3, 0}, .shape = Shape::sphere(0.5f)});
  world.create_distance_joint({.a = near_ball, .b = far_ball});
  const DebugOptions only_joints{.shapes = false, .contacts = false, .region = region};
  CHECK(world.debug_lines(only_joints).size() == 3);
  DebugOptions elsewhere = only_joints;
  elsewhere.region = Aabb{{0, 10, 0}, {100, 20, 5}};
  CHECK(world.debug_lines(elsewhere).empty());
}

TEST_CASE("Debug lines show the contacts of a region and of categories")
{
  World world;
  add_ground(world);
  for (const f32 x : {0.0f, 20.0f}) {
    world.create_body({.position = {x, 0.5f, 0}, .shape = Shape::sphere(0.5f), .filter = {.category = 2}});
  }
  simulate(world, 0.1f);
  const Aabb region{{-1, -1, -1}, {1, 1, 1}};
  CHECK(world.debug_lines({.shapes = false}).size() == 2);
  CHECK(world.debug_lines({.shapes = false, .region = region}).size() == 1);
  CHECK(world.debug_lines({.shapes = false, .mask = 2}).size() == 2);
  CHECK(world.debug_lines({.shapes = false, .mask = 4}).empty());
}

TEST_CASE("This processor can run the library")
{
  CHECK(is_cpu_supported());
}

TEST_CASE("Overlap queries accept shapes, points and boxes")
{
  World world;
  add_ground(world);
  add_row_of_balls(world);
  CHECK(world.overlap(Shape::sphere(1.2f), {{1, 0.5f, 0}, {}}).size() == 3);
  CHECK(world.overlap(Vec3{2, 0.5f, 0}).size() == 1);
  CHECK(world.overlap(Aabb{{-1, 0.2f, -1}, {2.2f, 1, 1}}).size() == 2);

  // Often enough for the tree to prepare itself for queries.
  const Aabb everywhere{Vec3::splat(-FLT_MAX), Vec3::splat(FLT_MAX)};
  for (i32 i = 0; i < 100; i++) {
    REQUIRE(world.overlap(everywhere).size() == 6);
  }
}

TEST_CASE("Shape casts stop at the first collider in their way")
{
  World world;
  add_ground(world);
  const Array<Body> balls = add_row_of_balls(world);
  const auto hit = world.shape_cast(Shape::box({0.25f, 0.25f, 0.25f}), {{2, 5, 0}, {}}, {0, -10, 0});
  REQUIRE(hit);
  if (hit) {
    CHECK((hit->collider.body() == balls[1]));
    CHECK(hit->fraction == near((5 - 1.25f) / 10, 1e-3));
    CHECK(hit->normal.y == near(1, 1e-3));
    CHECK(hit->point.y == near(1, 1e-3));
  }
  CHECK_FALSE(world.shape_cast(Shape::sphere(0.4f), {{1, 5, 3}, {}}, {0, -4, 0}));
}

TEST_CASE("Shape casts stop at the surface of a mesh")
{
  World world;
  world.create_static({.shape = grid_mesh(10, 10, [](f32 x, f32) {
    return x * 0.5f;
  })});
  const auto hit = world.shape_cast(Shape::sphere(0.5f), {{0, 5, 0}, {}}, {0, -10, 0});
  REQUIRE(hit);
  if (hit) {
    const Vec3 normal = normalize(Vec3{-0.5f, 1, 0});
    CHECK(dot(hit->normal, normal) > 0.9999f);
    CHECK(5 - 10 * hit->fraction == near(0.5f / normal.y, 1e-3));
  }
}

TEST_CASE("Bodies that were moved by hand are found and touch at their new place")
{
  World world;
  world.create_static({.position = {0, -1, 0}, .shape = Shape::box({50, 1, 50})});
  Array<Body> boxes;
  for (i32 i = 0; i < 50; i++) {
    boxes.push_back(world.create_body({.position = {f32(i) * 2 - 50, 30, 0}, .shape = Shape::box({0.5f, 0.5f, 0.5f})}));
  }
  world.step(time_step);

  // Ten stacks of five.
  for (i32 i = 0; i < 50; i++) {
    boxes[i].set_position({f32(i % 10) * 2 - 10, 0.5f + f32(i / 10), 5});
  }
  const auto hit = world.raycast(Ray::between({-10, 20, 5}, {-10, -5, 5}));
  REQUIRE(hit);
  if (hit) {
    CHECK((hit->collider.body() == boxes[40]));
  }

  simulate(world, 2);
  for (i32 i = 0; i < 50; i++) {
    CHECK(boxes[i].position().y == near(0.5f + f32(i / 10), 0.03));
  }
}

TEST_CASE("Shapes that belong to no body can be collided with the world")
{
  World world;
  add_ground(world);
  const Body wall = world.create_static({.position = {2, 2, 0}, .shape = Shape::box({0.5f, 2, 2})});
  world.create_static({.shape = Shape::sphere(3), .trigger = true});
  const Shape ball = Shape::sphere(1);
  const Transform pose{{0.6f, 0.9f, 0}, {}};
  CHECK(world.overlaps(ball, pose));
  CHECK_FALSE(world.overlaps(ball, {{-5, 5, 0}, {}}));
  CHECK_FALSE(world.overlaps(ball, pose, {.mask = 2}));

  i32 visit_count = 0;
  const auto stop = [&](const Collider &) {
    visit_count++;
    return false;
  };
  world.for_each_overlap(ball, pose, stop);
  CHECK(visit_count == 1);

  i32 contact_count = 0;
  const auto check_contact = [&](const ShapeContact &contact) {
    contact_count++;
    REQUIRE(contact.manifolds.size() == 1);
    const ContactManifold &manifold = contact.manifolds[0];
    const bool is_wall = contact.collider.body() == wall;
    CHECK(distance(manifold.normal, is_wall ? Vec3{1, 0, 0} : Vec3{0, -1, 0}) < 1e-4f);
    CHECK(manifold.points[0].separation == near(-0.1, 1e-4));
  };
  world.for_each_contact(ball, pose, check_contact);
  CHECK(contact_count == 2);
  world.for_each_contact(ball, {{-5, 1.05f, 0}, {}}, check_contact);
  CHECK(contact_count == 2);
}

TEST_CASE("Queries give the same answers from many threads at once")
{
  World world;
  add_ground(world);
  Random random;
  for (i32 i = 0; i < 300; i++) {
    const Vec3 position{random.between(-20, 20), random.between(0, 5), random.between(-20, 20)};
    world.create_body({.position = position, .shape = Shape::capsule(0.3f, 0.4f)});
  }

  struct Answer {
    f32 ray_fraction = 1;
    f32 cast_fraction = 1;
    std::size_t overlap_count = 0;
    Vec3 character{};

    bool operator==(const Answer &) const = default;
  };

  const Shape ball = Shape::sphere(0.5f);
  const auto answer_all = [&](Array<Answer> &answers) {
    Random places(5);
    for (Answer &answer : answers) {
      const Vec3 from{places.between(-20, 20), 6, places.between(-20, 20)};
      const Vec3 to{places.between(-20, 20), 0.5f, places.between(-20, 20)};
      const auto ray_hit = world.raycast(Ray::between(from, to));
      const auto cast_hit = world.shape_cast(ball, {from, {}}, to - from);
      answer.ray_fraction = ray_hit ? ray_hit->fraction : 1;
      answer.cast_fraction = cast_hit ? cast_hit->fraction : 1;
      answer.overlap_count = world.overlap(ball, {to, {}}).size();
      answer.character = world.move_character({}, {.position = to, .velocity = {3, 0, 1}}, time_step).position;
    }
  };

  i32 wrong_count = 0;
  for (i32 round = 0; round < 10; round++) {
    // A step changes the trees, so the threads race to prepare them for queries again.
    world.step(time_step);
    Array<Answer> answers[4];
    for (Array<Answer> &list : answers) {
      list.resize(300);
    }
    {
      Array<std::jthread> threads;
      for (Array<Answer> &list : answers) {
        threads.emplace_back([&] {
          answer_all(list);
        });
      }
    }
    for (const Array<Answer> &list : answers) {
      wrong_count += list != answers[0];
    }
  }
  CHECK(wrong_count == 0);
}
