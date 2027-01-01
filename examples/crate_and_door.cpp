#include <tumble>
#include <cstdio>

// A crate falls on the ground next to a door, and a ray cast kicks the door open.
int main()
{
  using namespace tumble;

  constexpr f32 time_step = 1 / 60.0f;
  World world;
  world.create_static(Shape::box({50, 1, 50}), {{0, -1, 0}, {}});

  const Body crate = world.create_body(
    {.position = {0, 5, 0}},
    {Shape::box({0.5f, 0.5f, 0.5f}), Material{.friction = 0.6f}});
  const Body door = world.create_body({.position = {3, 1.01f, 0}}, Shape::box({0.5f, 1, 0.05f}));
  const Joint hinge = world.create_joint(
    HingeJointOptions{
      .a = door,
      .anchor = {2.5f, 1, 0},
      .axis = {0, 1, 0},
      .limits = Range{-radians(90), radians(90)}});

  for (i32 i = 0; i < 120; i++) {
    world.step(time_step);
    for (const HitEvent &hit : world.events().hits) {
      std::printf("hit at y = %.2f with %.1f m/s\n", hit.point.y, hit.approach_speed);
    }
  }
  std::printf("the crate rests at y = %.2f\n", crate.position().y);

  const auto hit = world.raycast(Ray::between({3.4f, 1, 5}, {3.4f, 1, -5}));
  if (!hit) {
    std::puts("the ray missed the door");
    return 1;
  }
  hit->collider.body().apply_impulse_at({0, 0, -200}, hit->point);
  for (i32 i = 0; i < 60; i++) {
    world.step(time_step);
  }
  std::printf("the door is open by %.0f degrees\n", std::fabs(hinge.value()) * 180 / pi);
  return 0;
}
