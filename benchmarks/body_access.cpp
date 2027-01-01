#include "engines.hpp"
#include "scene_parts.hpp"
#include "suites.hpp"
#include <type_traits>

namespace benchmarks {
namespace {

Benchmark body_benchmark(const char *name)
{
  return {.group = "body", .name = name, .unit = nanoseconds};
}

// Times access(body, index) for a thousand boxes.
template <class Engine, class Access>
f64 time_access(Engine &engine, Access &&access)
{
  constexpr i32 count = 1000;
  const auto shape = engine.make_shape(ShapeKind::box);
  std::vector<typename Engine::Body> bodies;
  for (i32 i = 0; i < count; i++) {
    bodies.push_back(engine.add_body(shape, {f32(i % 32) * 2, 0, f32(i / 32) * 2}));
  }
  engine.step();
  return time_per_call(count, [&](i32 i) {
    access(bodies[i], i);
  });
}

} // namespace

void run_body_access(Harness &harness)
{
  run_both(harness, body_benchmark("move to another place"), [](auto &engine) {
    i32 calls = 0;
    return time_access(engine, [&](auto &body, i32 i) {
      calls++;
      engine.move_to(body, {f32(i % 32) * 2, f32(calls % 7), f32(i / 32) * 2});
    });
  });
  run_both(harness, body_benchmark("apply force"), [](auto &engine) {
    return time_access(engine, [&](auto &body, i32) {
      engine.apply_force(body, {1, 2, 3});
    });
  });
  run_both(harness, body_benchmark("set velocity"), [](auto &engine) {
    return time_access(engine, [&](auto &body, i32 i) {
      engine.set_velocity(body, {f32(i), 2, 3});
    });
  });
  run_both(harness, body_benchmark("read position"), [](auto &engine) {
    return time_access(engine, [&](auto &body, i32) {
      sink = engine.position_of(body).x;
    });
  });
  run_tumble(harness, body_benchmark("apply impulse at point"), [](TumbleEngine &engine) {
    return time_access(engine, [](Body &body, i32) {
      body.apply_impulse_at({1, 2, 3}, {0, 1, 0});
    });
  });
}

} // namespace benchmarks
