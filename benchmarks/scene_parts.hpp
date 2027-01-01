#pragma once

#include "harness.hpp"
#include "scene.hpp"
#include <span>

// Pieces that several suites build their worlds from.
namespace benchmarks {

/// Mean time of a step in microseconds, after some steps that are not measured.
template <class Engine>
f64 time_per_step(Engine &engine, i32 warm_up_steps, i32 measured_steps)
{
  for (i32 i = 0; i < warm_up_steps; i++) {
    engine.step();
  }
  const f64 start = now_in_microseconds();
  for (i32 i = 0; i < measured_steps; i++) {
    engine.step();
  }
  return (now_in_microseconds() - start) / measured_steps;
}

template <class Engine>
void add_floor(Engine &engine, f32 half_width)
{
  engine.add_body(engine.make_box({half_width, 1, half_width}), {0, -1, 0}, {.type = BodyType::static_body});
}

/// A floor with four walls.
template <class Engine>
void add_pit(Engine &engine, f32 half_width)
{
  const BodySettings fixed{.type = BodyType::static_body};
  const f32 wall_distance = half_width + 1;
  add_floor(engine, half_width + 2);
  for (const f32 side : {-1.0f, 1.0f}) {
    engine.add_body(engine.make_box({1, 15, half_width + 2}), {side * wall_distance, 15, 0}, fixed);
  }
  for (const f32 side : {-1.0f, 1.0f}) {
    engine.add_body(engine.make_box({half_width + 2, 15, 1}), {0, 15, side * wall_distance}, fixed);
  }
}

/// Where a block of bodies goes: layers of `per_side` * `per_side` bodies, from `bottom` up.
struct Block {
  i32 count;
  i32 per_side;
  f32 spacing;
  f32 bottom = 0;
};

/// Adds randomly turned and slightly displaced bodies with alternating shapes.
template <class Engine>
void add_block(Engine &engine, std::span<const ShapeKind> kinds, const Block &block)
{
  std::vector<typename Engine::Shape> shapes;
  for (const ShapeKind kind : kinds) {
    shapes.push_back(engine.make_shape(kind));
  }
  Random random;
  const f32 first = f32(block.per_side - 1) * 0.5f;
  for (i32 i = 0; i < block.count; i++) {
    const i32 column = i % block.per_side;
    const i32 row = i / block.per_side % block.per_side;
    const i32 layer = i / (block.per_side * block.per_side);
    const Vec3 position{
      (f32(column) - first) * block.spacing,
      block.bottom + f32(layer) * block.spacing,
      (f32(row) - first) * block.spacing};
    const Quat rotation = random.rotation();
    engine.add_body(shapes[std::size_t(i) % shapes.size()], position + random.point(0.05f), {.rotation = rotation});
  }
}

template <class Engine>
void add_block(Engine &engine, ShapeKind kind, const Block &block)
{
  add_block(engine, std::span(&kind, 1), block);
}

/// 4000 bodies of every convex shape, 2 m apart, for queries.
template <class Engine>
void add_crowd(Engine &engine)
{
  add_block(engine, convex_kinds, {.count = 4000, .per_side = 16, .spacing = 2});
  engine.step();
}

} // namespace benchmarks
