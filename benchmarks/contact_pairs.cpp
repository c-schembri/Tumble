#include "engines.hpp"
#include "scene_parts.hpp"
#include "suites.hpp"

namespace benchmarks {
namespace {

bool is_surface(ShapeKind kind)
{
  return kind == ShapeKind::mesh || kind == ShapeKind::height_field;
}

// From the centre of a shape to its top or bottom.
f32 half_height_of(ShapeKind kind)
{
  switch (kind) {
  case ShapeKind::sphere:
    return 0.5f;
  case ShapeKind::capsule:
    return 0.65f;
  case ShapeKind::box:
    return 0.4f;
  case ShapeKind::hull:
    return 0.475f;
  default:
    return 0;
  }
}

template <class Engine>
auto make_base(Engine &engine, ShapeKind kind, const Surface &surface)
{
  switch (kind) {
  case ShapeKind::mesh:
    return engine.make_mesh(surface);
  case ShapeKind::height_field:
    return engine.make_height_field(surface);
  default:
    return engine.make_shape(kind);
  }
}

void run_pair(Harness &harness, ShapeKind top_kind, ShapeKind base_kind)
{
  const std::string name = std::string(name_of(top_kind)) + " on " + name_of(base_kind);
  const Surface surface(4, 0.75f, 0);
  run_all(harness, {.group = "pair", .name = name, .unit = nanoseconds_per_contact}, [&](auto &engine) {
    // The upper body is pressed into the lower one a little and spins without friction, so its contact changes in every
    // step.
    const auto top = engine.make_shape(top_kind);
    const auto base = make_base(engine, base_kind, surface);
    const f32 height = half_height_of(base_kind) + half_height_of(top_kind) - 0.002f;
    for (i32 i = 0; i < 1000; i++) {
      const Vec3 position{f32(i % 32) * 4, 0, f32(i / 32) * 4};
      engine.add_body(base, position, {.type = BodyType::static_body, .friction = 0});
      const auto body = engine.add_body(
        top,
        position + Vec3{0, height, 0},
        {.rotation = Quat::axis_angle({0, 1, 0}, f32(i)), .friction = 0});
      engine.set_spin(body, {0, 2, 0});
    }
    return time_per_step(engine, 5, 40);
  });
}

} // namespace

void run_contact_pairs(Harness &harness)
{
  for (const ShapeKind base : all_kinds) {
    for (const ShapeKind top : convex_kinds) {
      if (top <= base || is_surface(base)) {
        run_pair(harness, top, base);
      }
    }
  }
}

} // namespace benchmarks
