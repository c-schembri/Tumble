#include "support.hpp"
#include <thread>

using namespace support;

// Five balls in a row along x, 2 m apart.
static Array<Body> add_row_of_balls(World &world)
{
  Array<Body> balls;
  for (i32 i = 0; i < 5; i++) {
    balls.push_back(world.create_body({.position = {f32(i) * 2, 0.5f, 0}}, Shape::sphere(0.5f)));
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

TEST_CASE("Overlap queries accept shapes, points and boxes")
{
  World world;
  add_ground(world);
  add_row_of_balls(world);
  CHECK(world.overlap(Shape::sphere(1.2f), {{1, 0.5f, 0}, {}}).size() == 3);
  CHECK(world.overlap(Vec3{2, 0.5f, 0}).size() == 1);
  CHECK(world.overlap(Aabb{{-1, 0.2f, -1}, {2.2f, 1, 1}}).size() == 2);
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
  world.create_static(grid_mesh(10, 10, [](f32 x, f32) {
    return x * 0.5f;
  }));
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
  world.create_static(Shape::box({50, 1, 50}), {{0, -1, 0}, {}});
  Array<Body> boxes;
  for (i32 i = 0; i < 50; i++) {
    boxes.push_back(world.create_body({.position = {f32(i) * 2 - 50, 30, 0}}, Shape::box({0.5f, 0.5f, 0.5f})));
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
  const Body wall = world.create_static(Shape::box({0.5f, 2, 2}), {{2, 2, 0}, {}});
  world.create_static(ColliderOptions(Shape::sphere(3), Transform{}).as_trigger());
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
    world.create_body({.position = position}, Shape::capsule(0.3f, 0.4f));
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
