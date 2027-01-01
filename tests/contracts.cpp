#include <tumble>
#include <csignal>
#include <cstdlib>
#include <string_view>

#if defined(_MSC_VER)
#include <crtdbg.h>
#endif

// Breaks the contract named on the command line. CTest looks for the message that precedes the abort.
using namespace tumble;

struct Misuse {
  std::string_view name;
  void (*run)();
};

static void use_destroyed_body()
{
  World world;
  Body body = world.create_body({}, Shape::sphere(1));
  body.destroy();
  body.position();
}

static void use_destroyed_collider()
{
  World world;
  Body body = world.create_body({}, Shape::sphere(1));
  const Collider collider = body.colliders()[0];
  body.destroy();
  collider.shape();
}

static void join_body_of_another_world()
{
  World world;
  World other;
  const Body a = world.create_body({}, Shape::sphere(1));
  const Body b = other.create_body({}, Shape::sphere(1));
  world.create_joint(BallJointOptions{.a = a, .b = b});
}

static void join_body_to_itself()
{
  World world;
  const Body body = world.create_body({}, Shape::sphere(1));
  world.create_joint(BallJointOptions{.a = body, .b = body});
}

static void change_world_during_step()
{
  World world({.threads = 1});
  world.create_static(Shape::box({1, 1, 1}));
  const Body ball = world.create_body({.position = {0, 1, 0}}, Shape::sphere(0.5f));
  world.set_pair_filter([ball](const Collider &, const Collider &) {
    Body body = ball;
    body.destroy();
    return true;
  });
  world.step(0.01f);
}

static constexpr Misuse misuses[] = {
  {"empty_handle",
    [] {
      Body{}.position();
    }},
  {"destroyed_body", use_destroyed_body},
  {"destroyed_collider", use_destroyed_collider},
  {"other_world", join_body_of_another_world},
  {"same_body", join_body_to_itself},
  {"change_during_step", change_world_during_step},
  {"negative_radius",
    [] {
      Shape::sphere(-1);
    }},
  {"nan_radius",
    [] {
      Shape::sphere(std::nanf(""));
    }},
  {"flat_box",
    [] {
      Shape::box({1, 0, 1});
    }},
  {"negative_mass",
    [] {
      World world;
      world.create_body({}, Shape::sphere(1)).set_mass(-1);
    }},
  {"contact_of_surface",
    [] {
      const f32 heights[4] = {};
      const auto field = Shape::height_field({.columns = 2, .rows = 2, .heights = heights});
      World().for_each_contact(*field, {}, [](const ShapeContact &) {
      });
    }},
  {"nan_step", [] {
     World().step(std::nanf(""));
   }}};

int main(int argc, char **argv)
{
#if defined(_MSC_VER)
  // Keeps abort() from opening a dialog.
  _set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
#endif
  // CTest counts a process that dies from a signal as failed, whatever it printed.
  std::signal(SIGABRT, [](int) {
    std::_Exit(3);
  });
  const std::string_view name = argc > 1 ? argv[1] : "";
  for (const Misuse &misuse : misuses) {
    if (misuse.name == name) {
      misuse.run();
      std::puts("the contract was not checked");
      return 1;
    }
  }
  std::puts("unknown contract");
  return 2;
}
