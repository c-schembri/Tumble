#include "engines.hpp"
#include "scene_parts.hpp"
#include "suites.hpp"

namespace benchmarks {
namespace {

Benchmark scene(const char *name)
{
  return {.group = "scene", .name = name, .unit = milliseconds_per_step, .threaded = true};
}

void run_piles(Harness &harness)
{
  const auto run_pile = [&](const char *name, ShapeKind kind) {
    run_all(harness, scene(name), [&](auto &engine) {
      add_pit(engine, 6);
      add_block(engine, kind, {.count = 1500, .per_side = 10, .spacing = 1.15f, .bottom = 1});
      return time_per_step(engine, 180, 120);
    });
  };
  run_pile("pile of 1500 spheres", ShapeKind::sphere);
  run_pile("pile of 1500 capsules", ShapeKind::capsule);
  run_pile("pile of 1500 boxes", ShapeKind::box);
  run_pile("pile of 1500 hulls (20 vertices)", ShapeKind::hull);

  run_all(harness, scene("pile of 10000 mixed shapes"), [](auto &engine) {
    add_pit(engine, 12);
    add_block(engine, convex_kinds, {.count = 10000, .per_side = 20, .spacing = 1.15f, .bottom = 1});
    return time_per_step(engine, 150, 60);
  });
}

void run_landscapes(Harness &harness)
{
  const auto drop_shapes = [](auto &engine, const auto &ground) {
    engine.add_body(ground, {}, {.type = BodyType::static_body});
    add_block(engine, convex_kinds, {.count = 1500, .per_side = 20, .spacing = 1.6f, .bottom = 2.5f});
    return time_per_step(engine, 180, 120);
  };
  const Surface surface(100, 0.8f, 1.2f);
  run_all(harness, scene("1500 mixed shapes on a mesh (20k triangles)"), [&](auto &engine) {
    return drop_shapes(engine, engine.make_mesh(surface));
  });
  run_all(harness, scene("1500 mixed shapes on a height field (100x100)"), [&](auto &engine) {
    return drop_shapes(engine, engine.make_height_field(surface));
  });
}

void run_stacks(Harness &harness)
{
  run_all(harness, scene("pyramid of 820 boxes"), [](auto &engine) {
    constexpr i32 row_count = 40;
    add_floor(engine, 60);
    const auto cube = engine.make_box({0.5f, 0.5f, 0.5f});
    for (i32 row = 0; row < row_count; row++) {
      const i32 column_count = row_count - row;
      for (i32 column = 0; column < column_count; column++) {
        const f32 x = (f32(column) - f32(column_count - 1) * 0.5f) * 1.05f;
        engine.add_body(cube, {x, 0.5f + f32(row), 0});
      }
    }
    return time_per_step(engine, 30, 120);
  });

  run_all(harness, scene("200 stacks of 8 boxes"), [](auto &engine) {
    add_floor(engine, 60);
    const auto cube = engine.make_box({0.5f, 0.5f, 0.5f});
    for (i32 stack = 0; stack < 200; stack++) {
      for (i32 level = 0; level < 8; level++) {
        engine.add_body(cube, {f32(stack % 20) * 3 - 30, 0.5f + f32(level), f32(stack / 20) * 3 - 15});
      }
    }
    return time_per_step(engine, 60, 120);
  });
}

void run_sparse_scenes(Harness &harness)
{
  run_all(harness, scene("4000 free bodies, no contacts"), [](auto &engine) {
    add_block(engine, ShapeKind::sphere, {.count = 4000, .per_side = 16, .spacing = 3});
    return time_per_step(engine, 30, 120);
  });

  Benchmark sleeping = scene("4000 sleeping bodies");
  sleeping.threaded = false;
  sleeping.sleeping = true;
  run_all(harness, sleeping, [](auto &engine) {
    add_floor(engine, 120);
    const auto cube = engine.make_box({0.5f, 0.5f, 0.5f});
    for (i32 i = 0; i < 4000; i++) {
      engine.add_body(cube, {f32(i % 64) * 1.5f - 48, 0.5f, f32(i / 64) * 1.5f - 48});
    }
    return time_per_step(engine, 150, 100);
  });
}

void run_special_bodies(Harness &harness)
{
  run_all(harness, scene("1000 kinematic boxes pushing 1000 spheres"), [](auto &engine) {
    add_floor(engine, 120);
    const auto cube = engine.make_box({0.5f, 0.5f, 0.5f});
    const auto ball = engine.make_shape(ShapeKind::sphere);
    for (i32 i = 0; i < 1000; i++) {
      const Vec3 position{f32(i % 32) * 3 - 48, 0.5f, f32(i / 32) * 3 - 48};
      const auto pusher = engine.add_body(cube, position, {.type = BodyType::kinematic_body});
      engine.set_velocity(pusher, {0.5f, 0, 0});
      engine.add_body(ball, position + Vec3{1.05f, 0, 0});
    }
    return time_per_step(engine, 60, 120);
  });

  run_all(harness, scene("1000 bodies inside triggers"), [](auto &engine) {
    const auto zone = engine.make_box({1, 1, 1});
    const auto visitor = engine.make_shape(ShapeKind::box);
    for (i32 i = 0; i < 1000; i++) {
      const Vec3 position{f32(i % 32) * 4 - 64, 0, f32(i / 32) * 4 - 64};
      engine.add_body(zone, position, {.type = BodyType::static_body, .trigger = true});
      engine.add_body(visitor, position, {.type = BodyType::kinematic_body});
    }
    return time_per_step(engine, 10, 100);
  });
}

} // namespace

void run_scenes(Harness &harness)
{
  run_piles(harness);
  run_landscapes(harness);
  run_stacks(harness);
  run_sparse_scenes(harness);
  run_special_bodies(harness);
}

} // namespace benchmarks
