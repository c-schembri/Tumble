#include "support.hpp"
#include <cstring>

using namespace support;

static u64 hash_poses(const World &world)
{
  u64 hash = 1469598103934665603ull;
  for (const Body &body : world.bodies()) {
    const Transform pose = body.transform();
    u8 bytes[sizeof pose];
    std::memcpy(bytes, &pose, sizeof pose);
    for (const u8 byte : bytes) {
      hash = (hash ^ byte) * 1099511628211ull;
    }
  }
  return hash;
}

// Drops 600 shapes, some of them joined, into a bowl. Returns a hash of their final poses.
static u64 simulate_pile(i32 threads)
{
  World world({.threads = threads});
  world.create_static(grid_mesh(30, 30, [](f32 x, f32 z) {
    return 0.05f * (x * x + z * z) * 0.5f;
  }));
  const Shape shapes[] =
    {Shape::sphere(0.3f), Shape::capsule(0.2f, 0.3f), Shape::box({0.3f, 0.2f, 0.4f}), Shape::cylinder(0.3f, 0.3f, 10)};
  Random random;
  Body last;
  for (i32 i = 0; i < 600; i++) {
    const Vec3 position{random.between(-4, 4), 2 + f32(i) * 0.04f, random.between(-4, 4)};
    const Vec3 axis{1, random.unit(), 0};
    const Quat rotation = Quat::axis_angle(axis, random.between(0, 3));
    const Body body = world.create_body({.position = position, .rotation = rotation}, shapes[i % 4]);
    if (i % 10 == 9) {
      world.create_joint(
        DistanceJointOptions{
          .a = last,
          .b = body,
          .anchor_a = last.position(),
          .anchor_b = body.position(),
          .limits = Range{0, 2}});
    }
    last = body;
  }
  simulate(world, 5);

  i32 escaped_count = 0;
  for (const Body &body : world.bodies()) {
    escaped_count += body.position().y < -1;
  }
  CHECK(escaped_count == 0);
  return hash_poses(world);
}

TEST_CASE("Results don't depend on the number of threads")
{
  const u64 expected = simulate_pile(1);
  CHECK(simulate_pile(1) == expected);
  CHECK(simulate_pile(3) == expected);
  CHECK(simulate_pile(12) == expected);
}

// Creates, changes and destroys bodies and joints at random.
class RandomUser {
public:
  explicit RandomUser(World &world) : world_(world)
  {
  }

  void act(i32 round)
  {
    const f32 choice = random_.unit();
    if (choice < 0.45f || bodies_.size() < 5) {
      bodies_.push_back(world_.create_body({.position = random_position()}, shapes_[round % 4]));
    } else if (choice < 0.6f) {
      destroy_body();
    } else if (choice < 0.7f) {
      join_bodies(choice < 0.65f);
    } else if (choice < 0.75f) {
      destroy_joint();
    } else if (choice < 0.8f) {
      random_body().set_enabled(choice < 0.77f);
    } else if (choice < 0.81f) {
      random_body().set_type(BodyType::kinematic_body);
    } else if (choice < 0.82f) {
      random_body().set_type(BodyType::static_body);
    } else if (choice < 0.84f) {
      random_body().set_type(BodyType::dynamic_body);
    } else if (choice < 0.88f) {
      random_body().set_transform({random_position(), {}});
    } else if (choice < 0.92f) {
      random_body().sleep();
    } else if (choice < 0.95f) {
      random_body().add_collider({shapes_[(round + 1) % 4], Transform{{0.3f, 0, 0}, {}}});
    }
  }

  void destroy_all_bodies()
  {
    for (Body &body : bodies_) {
      body.destroy();
    }
    bodies_.clear();
  }

private:
  Vec3 random_position()
  {
    return {random_.between(-3, 3), random_.between(0.5f, 6), random_.between(-3, 3)};
  }

  Body random_body()
  {
    return bodies_[random_.index(bodies_.size())];
  }

  void destroy_body()
  {
    Body &body = bodies_[random_.index(bodies_.size())];
    body.destroy();
    body = bodies_.back();
    bodies_.pop_back();
  }

  void join_bodies(bool collide_connected)
  {
    const Body a = random_body();
    const Body b = random_body();
    if (a == b) {
      return;
    }
    const Vec3 anchor = (a.position() + b.position()) * 0.5f;
    joints_.push_back(
      world_.create_joint(BallJointOptions{.a = a, .b = b, .anchor = anchor, .collide_connected = collide_connected}));
  }

  void destroy_joint()
  {
    if (joints_.empty()) {
      return;
    }
    // Joints also disappear with their bodies.
    if (joints_.back().is_valid()) {
      joints_.back().destroy();
    }
    joints_.pop_back();
  }

  World &world_;
  Random random_;
  Array<Body> bodies_;
  Array<Joint> joints_;
  const Shape shapes_[4] =
    {Shape::sphere(0.3f), Shape::capsule(0.2f, 0.3f), Shape::box({0.3f, 0.2f, 0.4f}), Shape::cylinder(0.3f, 0.3f, 10)};
};

TEST_CASE("Random changes between steps leave nothing behind")
{
  World world({.threads = 4});
  add_ground(world);
  RandomUser user(world);
  for (i32 round = 0; round < 1500; round++) {
    user.act(round);
    world.step(time_step);
  }

  bool all_nearby = true;
  for (const Body &body : world.bodies()) {
    all_nearby = all_nearby && is_finite(body.position()) && length(body.position()) < 1e4f;
  }
  CHECK(all_nearby);

  user.destroy_all_bodies();
  world.step(time_step);
  CHECK(world.stats().contacts == 0);
  CHECK(world.stats().joints == 0);
  CHECK(world.stats().bodies == 1);
}
