#include <tumble>
#include <cstdio>
#include <cstdlib>

// Prints what Tumble does next to what physics expects. rp3d.cpp runs the same scenes on ReactPhysics3D.
using namespace tumble;

static constexpr f32 time_step = 1.0f / 60;

static Shape hull_of(std::span<const Vec3> points)
{
  const auto hull = Shape::hull(points);
  if (!hull) {
    std::exit(report_error(hull));
  }
  return *hull;
}

static void add_ground(World &world)
{
  world.create_static({.position = {0, -1, 0}, .shape = Shape::box({100, 1, 100})});
}

static void simulate(World &world, i32 steps)
{
  for (i32 i = 0; i < steps; i++) {
    world.step(time_step);
  }
}

static void show_compound_inertia()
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
  std::printf(
    "[inertia]   dumbbell spun about its own axis: expected 1.000 rad/s, got %.3f\n",
    length(dumbbell.angular_velocity()));
}

static void show_hull_center_of_mass()
{
  const Vec3 tetrahedron[] = {{0, 0, 0}, {4, 0, 0}, {0, 4, 0}, {0, 0, 4}};
  const Vec3 center = hull_of(tetrahedron).mass_properties(1).center;
  std::printf(
    "[com]       tetrahedron centroid: expected (1, 1, 1), got (%.2f, %.2f, %.2f)\n",
    center.x,
    center.y,
    center.z);
}

static void show_scaled_hull()
{
  const Vec3 corners[] =
    {{-1, -1, -1}, {1, -1, -1}, {-1, 1, -1}, {1, 1, -1}, {-1, -1, 1}, {1, -1, 1}, {-1, 1, 1}, {1, 1, 1}};
  const auto scaled = hull_of(corners).scaled({5, 1, 1});
  if (!scaled) {
    std::exit(report_error(scaled));
  }
  const bool is_hit = scaled->raycast(Ray::between({3, 10, 0}, {3, -10, 0})).has_value();
  const bool is_inside = scaled->contains({3, 0, 0});
  std::printf(
    "[scale]     cube hull scaled x5, ray and point at x = 3: expected hit, inside, got %s, %s\n",
    is_hit ? "hit" : "miss",
    is_inside ? "inside" : "outside");
}

static void show_twist_friction()
{
  World world({.sleeping = false});
  add_ground(world);
  const f32 size = 0.05f;
  Body box = world.create_body({.position = {0, size, 0}, .shape = Shape::box({size, size, size})});
  simulate(world, 60);
  box.set_angular_velocity({0, 30, 0});
  i32 steps = 0;
  while (length(box.angular_velocity()) > 0.5f && steps < 600) {
    world.step(time_step);
    steps++;
  }

  // Under even pressure the mean lever arm of a square area is 0.765 times half its side.
  const f32 deceleration = 0.5f * 9.81f * 0.765f * size / (2.0f / 3 * size * size);
  std::printf(
    "[twist]     10 cm box spinning at 30 rad/s: expected to stop after ~%.0f steps, got %d\n",
    30 / deceleration / time_step,
    steps);
}

static void show_gyroscopic_motion()
{
  World world({.gravity = {}, .sleeping = false});
  const Body plate = world.create_body(
    {.shape = Shape::box({1.5f, 0.5f, 0.1f}), .angular_velocity = {0.01f, 5, 0.01f}});
  const auto momentum = [&] {
    const Vec3 local_velocity = inverse_rotate(plate.rotation(), plate.angular_velocity());
    return rotate(plate.rotation(), plate.mass_properties().inertia * local_velocity);
  };
  const Vec3 start = momentum();
  f32 lowest = 1;
  f32 worst_error = 0;
  for (i32 i = 0; i < 1200; i++) {
    world.step(time_step);
    lowest = std::fmin(lowest, rotate(plate.rotation(), {0, 1, 0}).y);
    worst_error = std::fmax(worst_error, length(momentum() - start) / length(start));
  }
  std::printf(
    "[gyro]      spin about the middle axis: expected flips (up.y = -1.00), got %.2f; momentum error %.2f%%\n",
    lowest,
    worst_error * 100);
}

static void show_tunneling()
{
  World world({.gravity = {}});
  world.create_static({.shape = Shape::box({0.1f, 5, 5})});
  const Body ball = world.create_body(
    {.position = {-5, 0, 0}, .shape = Shape::sphere(0.1f), .linear_velocity = {50, 0, 0}});
  simulate(world, 60);
  std::printf(
    "[ccd]       10 cm ball at 50 m/s against a 20 cm wall: expected x < 0, got x = %.1f\n",
    ball.position().x);
}

static void show_lying_capsule()
{
  // 4 m long and tilted by 2 mm.
  const Transform pose{{0, 0.495f, 0}, Quat::axis_angle({0, 0, 1}, pi / 2 + 0.0005f)};
  const auto manifolds = collide(Shape::capsule(0.5f, 2), pose, Shape::box({100, 1, 100}), {{0, -1, 0}, {}});
  i32 point_count = 0;
  for (const ContactManifold &manifold : manifolds) {
    point_count += manifold.point_count;
  }
  std::printf("[capsule]   lying capsule, both ends 4-6 mm deep: expected 2 contacts, got %d\n", point_count);
}

static void show_small_shapes()
{
  constexpr i32 pose_count = 2000;
  for (const f32 size : {0.008f, 0.025f, 0.05f, 0.1f, 0.5f}) {
    const Shape cube = Shape::box({size, size, size});
    const Shape ball = Shape::sphere(size * 0.5f);
    i32 tested_count = 0;
    i32 wrong_count = 0;
    for (i32 i = 0; i < pose_count; i++) {
      const f32 angle = f32(i) * 2.39996f;
      const f32 y = 1 - 2 * (f32(i) + 0.5f) / pose_count;
      const f32 ring_radius = std::sqrt(1 - y * y);
      const Vec3 direction{ring_radius * std::cos(angle), y, ring_radius * std::sin(angle)};
      const Vec3 center = direction * (size * (1.25f + f32(i * 7 % 100) / 100));
      const Vec3 nearest = max(Vec3::splat(-size), min(Vec3::splat(size), center));
      const f32 gap = distance(center, nearest) - size * 0.5f;
      const bool is_grazing = std::fabs(gap) < 0.02f * size;
      if (is_grazing) {
        continue;
      }

      tested_count++;
      const bool is_touching = !collide(ball, {center, {}}, cube, {}).empty();
      wrong_count += is_touching != (gap < 0);
    }
    std::printf(
      "[scale-eps] sphere against a %.1f cm cube in %d poses: expected 0 wrong answers, got %d\n",
      size * 200,
      tested_count,
      wrong_count);
  }
}

static void show_stack(i32 height, bool sleeping)
{
  World world({.sleeping = sleeping});
  add_ground(world);
  Body top;
  for (i32 i = 0; i < height; i++) {
    top = world.create_body({.position = {0, 0.5f + f32(i), 0}, .shape = Shape::box({0.5f, 0.5f, 0.5f})});
  }
  simulate(world, 1200);
  const Vec3 position = top.position();
  std::printf(
    "[stack]     %d boxes for 20 s: expected top y = %.1f, got %.2f, drift %.4f m (sleeping %s)\n",
    height,
    f32(height) - 0.5f,
    position.y,
    std::hypot(position.x, position.z),
    sleeping ? "on" : "off");
}

int main()
{
  show_compound_inertia();
  show_hull_center_of_mass();
  show_scaled_hull();
  show_twist_friction();
  show_gyroscopic_motion();
  show_tunneling();
  show_lying_capsule();
  show_small_shapes();
  for (const bool sleeping : {false, true}) {
    show_stack(10, sleeping);
    show_stack(20, sleeping);
  }
}
