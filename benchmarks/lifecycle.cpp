#include "engines.hpp"
#include "scene_parts.hpp"
#include "suites.hpp"
#include <type_traits>

namespace benchmarks {
namespace {

constexpr i32 batch_size = 500;

Benchmark lifecycle(std::string name, Unit unit)
{
  return {.group = "lifecycle", .name = std::move(name), .unit = unit};
}

void run_bodies(Harness &harness)
{
  for (const ShapeKind kind : {ShapeKind::sphere, ShapeKind::box, ShapeKind::hull}) {
    const std::string name = std::string("create + destroy body with ") + name_of(kind);
    run_both(harness, lifecycle(name, microseconds), [&](auto &engine) {
      using Engine = std::remove_reference_t<decltype(engine)>;
      add_block(engine, ShapeKind::sphere, {.count = 2000, .per_side = 13, .spacing = 3});
      engine.step();
      const auto shape = engine.make_shape(kind);
      std::vector<typename Engine::Body> bodies(batch_size);
      const f64 time = time_per_call(1, [&](i32) {
        for (i32 i = 0; i < batch_size; i++) {
          bodies[i] = engine.add_body(shape, {f32(i % 25) * 2, -20, f32(i / 25) * 2});
        }
        for (const auto &body : bodies) {
          engine.remove(body);
        }
      });
      return time / batch_size;
    });
  }
}

void run_joint_types(Harness &harness)
{
  for (const JointKind kind : joint_kinds) {
    const Benchmark benchmark = lifecycle(std::string("create + destroy ") + name_of(kind), microseconds);
    const auto measure = [&](auto &engine) {
      using Engine = std::remove_reference_t<decltype(engine)>;
      const auto shape = engine.make_box({0.4f, 0.1f, 0.2f});
      std::vector<typename Engine::Body> bodies;
      for (i32 i = 0; i <= batch_size; i++) {
        bodies.push_back(engine.add_body(shape, {f32(i), 0, 0}));
      }
      std::vector<typename Engine::Joint> joints(batch_size);
      const f64 time = time_per_call(1, [&](i32) {
        for (i32 i = 0; i < batch_size; i++) {
          joints[i] = engine.add_joint(kind, bodies[i], bodies[i + 1], {f32(i) + 0.5f, 0, 0});
        }
        for (const auto &joint : joints) {
          engine.remove(joint);
        }
      });
      return time / batch_size;
    };
    if (kind == JointKind::distance) {
      run_tumble(harness, benchmark, measure);
    } else {
      run_both(harness, benchmark, measure);
    }
  }
}

void run_shapes(Harness &harness)
{
  run_both(harness, lifecycle("create sphere shape", nanoseconds), [](auto &engine) {
    return time_per_call(1000, [&](i32) {
      engine.churn_sphere();
    });
  });
  run_both(harness, lifecycle("create capsule shape", nanoseconds), [](auto &engine) {
    return time_per_call(1000, [&](i32) {
      engine.churn_capsule();
    });
  });
  run_both(harness, lifecycle("create box shape", nanoseconds), [](auto &engine) {
    return time_per_call(1000, [&](i32) {
      engine.churn_box();
    });
  });
  for (const i32 count : {20, 100}) {
    const std::vector<Vec3> points = sphere_points(count, 1);
    const std::string name = "create convex hull with " + std::to_string(count) + " points";
    run_both(harness, lifecycle(name, microseconds), [&](auto &engine) {
      return time_per_call(20, [&](i32) {
        engine.churn_hull(points);
      });
    });
  }

  const Surface surface(100, 1, 1);
  constexpr std::size_t batches = 5;
  run_both(harness, lifecycle("create triangle mesh with 20k triangles", milliseconds), [&](auto &engine) {
    const auto work = [&](i32) {
      engine.churn_mesh(surface);
    };
    return time_per_call(1, work, batches);
  });
  run_both(harness, lifecycle("create height field with 100x100 cells", milliseconds), [&](auto &engine) {
    const auto work = [&](i32) {
      engine.churn_height_field(surface);
    };
    return time_per_call(1, work, batches);
  });
}

} // namespace

void run_lifecycle(Harness &harness)
{
  run_both(harness, lifecycle("create + destroy world", microseconds), [](auto &engine) {
    using Engine = std::remove_reference_t<decltype(engine)>;
    return time_per_call(20, [](i32) {
      const Engine another;
    });
  });
  run_bodies(harness);
  run_joint_types(harness);
  run_shapes(harness);
}

} // namespace benchmarks
