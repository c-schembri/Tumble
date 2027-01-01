#include <tumble>
#include <csignal>
#include <cstdlib>
#include <new>
#include <string_view>

#if defined(_MSC_VER)
#include <crtdbg.h>
#endif

// Breaks the contract named on the command line. CTest looks for the message that precedes the abort.
using namespace tumble;

static bool forbids_new = false;

// Every form of `new` that isn't told otherwise ends up here.
void *operator new(std::size_t bytes)
{
  if (forbids_new) {
    std::puts("allocated without the hooks");
    std::fflush(stdout);
    std::_Exit(1);
  }
  return std::malloc(bytes);
}

void operator delete(void *memory) noexcept
{
  std::free(memory);
}

void operator delete(void *memory, std::size_t) noexcept
{
  std::free(memory);
}

struct Misuse {
  std::string_view name;
  void (*run)();
};

static void use_destroyed_body()
{
  World world;
  Body body = world.create_body({.shape = Shape::sphere(1)});
  body.destroy();
  body.position();
}

static void use_destroyed_collider()
{
  World world;
  Body body = world.create_body({.shape = Shape::sphere(1)});
  const Collider collider = body.colliders()[0];
  body.destroy();
  collider.shape();
}

static void join_body_of_another_world()
{
  World world;
  World other;
  const Body a = world.create_body({.shape = Shape::sphere(1)});
  const Body b = other.create_body({.shape = Shape::sphere(1)});
  world.create_ball_joint({.a = a, .b = b});
}

static void join_body_to_itself()
{
  World world;
  const Body body = world.create_body({.shape = Shape::sphere(1)});
  world.create_ball_joint({.a = body, .b = body});
}

static void change_world_during_step()
{
  World world({.threads = 1});
  world.create_static({.shape = Shape::box({1, 1, 1})});
  const Body ball = world.create_body({.position = {0, 1, 0}, .shape = Shape::sphere(0.5f)});
  world.set_pair_filter([ball](const Collider &, const Collider &) {
    Body body = ball;
    body.destroy();
    return true;
  });
  world.step(0.01f);
}

static void use_empty_handle()
{
  Body{}.position();
}

static void print_contract(const char *reason, std::source_location location)
{
  std::printf("handled: %s, %s:%u\n", reason, location.file_name(), location.line());
  std::fflush(stdout);
}

static void run_out_of_memory()
{
  const MemoryHooks hooks{
    [](std::size_t, std::size_t, void *) -> void * {
      return nullptr;
    },
    [](void *, std::size_t, std::size_t, void *) {
    }};
  set_memory_hooks(hooks);
  World world;
}

// Hands out pieces of one block and never takes them back.
static void *allocate_from_block(std::size_t bytes, std::size_t alignment, void *)
{
  alignas(64) static unsigned char block[64 << 20];
  static std::size_t used = 0;
  used = (used + alignment - 1) / alignment * alignment;
  if (used + bytes > sizeof(block)) {
    return nullptr;
  }
  void *const memory = block + used;
  used += bytes;
  return memory;
}

static void use_every_kind_of_memory()
{
  const MemoryHooks hooks{allocate_from_block, [](void *, std::size_t, std::size_t, void *) {
                          }};
  set_memory_hooks(hooks);
  forbids_new = true;

  const Vec3 corners[] = {{-9, 0, -9}, {-9, 0, 9}, {9, 0, -9}, {9, 0, 9}};
  const u32 indices[] = {0, 1, 2, 2, 1, 3};
  const f32 heights[4] = {};
  const Shape mesh = *Shape::mesh(corners, indices);
  const Shape field = *Shape::height_field({.columns = 2, .rows = 2, .heights = heights, .scale = {18, 1, 18}});
  const Shape cylinder = Shape::cylinder(0.5f, 0.5f);

  World world;
  world.create_static({.shape = mesh});
  world.create_static({.position = {20, 0, 0}, .shape = *field.scaled({1, 2, 1})});
  world.create_static({.position = {40, 0, 0}, .shape = *mesh.scaled({1, 2, 1})});
  const Body a = world.create_body({.position = {0, 0.5f, 0}, .shape = cylinder});
  const Body b = world.create_body({.position = {20, 0.5f, 0}, .shape = *cylinder.scaled({1, 2, 1})});
  world.create_ball_joint({.a = a, .b = b});
  world.set_pair_filter([a](const Collider &, const Collider &) {
    return a.is_valid();
  });
  for (i32 i = 0; i < 10; i++) {
    world.step(0.01f);
  }
  world.raycast_all(Ray::between({0, 5, 0}, {0, -5, 0}));
  world.move_character({}, {.position = {5, 1, 0}, .velocity = {1, 0, 0}}, 0.01f);
  world.debug_lines();

  forbids_new = false;
  std::puts("all memory came from the hooks");
}

static constexpr Misuse misuses[] = {
  {"empty_handle", use_empty_handle},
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
      world.create_body({.shape = Shape::sphere(1)}).set_mass(-1);
    }},
  {"contact_of_surface",
    [] {
      const f32 heights[4] = {};
      const auto field = Shape::height_field({.columns = 2, .rows = 2, .heights = heights});
      World().for_each_contact(*field, {}, [](const ShapeContact &) {
      });
    }},
  {"nan_step",
    [] {
      World().step(std::nanf(""));
    }},
  {"out_of_memory", run_out_of_memory},
  {"handler",
    [] {
      set_contract_handler(print_contract);
      use_empty_handle();
    }},
  {"out_of_memory_handler",
    [] {
      set_contract_handler(print_contract);
      run_out_of_memory();
    }},
  {"default_handler",
    [] {
      set_contract_handler(print_contract);
      set_contract_handler({});
      use_empty_handle();
    }},
  {"failing_handler",
    [] {
      set_contract_handler([](const char *, std::source_location) {
        use_empty_handle();
      });
      World().step(-1);
    }},
  {"memory_hooks", use_every_kind_of_memory}};

int main(int argc, char **argv)
{
#if defined(_MSC_VER)
  // Keeps abort() from opening a dialog.
  _set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
#endif
  // CTest counts a process that dies from a signal as failed, whatever it printed.
  std::signal(SIGABRT, [](int) {
    std::puts("aborted");
    std::fflush(stdout);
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
