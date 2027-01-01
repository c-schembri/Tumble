#include "engines.hpp"
#include "scene_parts.hpp"
#include "suites.hpp"

// A zone of an online game the way its server sees it: hundreds of players walk over terrain between thousands of trees
// and props, of which only a few move at any time.
namespace benchmarks {
namespace {

constexpr i32 zone_cells = 256;
constexpr i32 player_count = 500;
constexpr f32 walking_speed = 5;

const Surface &terrain()
{
  static const Surface surface(zone_cells, 1, 1.5f);
  return surface;
}

Vec3 place_on_terrain(Random &random, f32 height)
{
  const Surface &surface = terrain();
  const i32 x = i32(random.between(0.05f, 0.95f) * f32(zone_cells));
  const i32 z = i32(random.between(0.05f, 0.95f) * f32(zone_cells));
  const f32 ground = surface.heights[std::size_t(z * surface.samples_per_side + x)];
  const f32 half_width = f32(zone_cells) * 0.5f;
  return {f32(x) - half_width, ground + height, f32(z) - half_width};
}

template <class Engine>
void add_scenery(Engine &engine)
{
  const BodySettings fixed{.type = BodyType::static_body};
  Random random;
  engine.add_body(engine.make_height_field(terrain()), {}, fixed);
  const auto trunk = engine.make_trunk();
  for (i32 i = 0; i < 3000; i++) {
    engine.add_body(trunk, place_on_terrain(random, 2), fixed);
  }
  const auto rock = engine.make_shape(ShapeKind::hull);
  for (i32 i = 0; i < 1000; i++) {
    engine.add_body(
      rock,
      place_on_terrain(random, 0.1f),
      {.rotation = random.rotation(), .type = BodyType::static_body});
  }
}

/// Walks straight ahead and turns now and then, and back at the edge of the zone.
class Walker {
public:
  explicit Walker(Random &random) : direction_(random.between(0, 6.28f))
  {
  }

  Vec3 velocity(Random &random, Vec3 position)
  {
    const f32 border = f32(zone_cells) * 0.45f;
    if (std::fabs(position.x) > border || std::fabs(position.z) > border) {
      direction_ = std::atan2(-position.z, -position.x);
    } else if (random.unit() < 0.01f) {
      direction_ = random.between(0, 6.28f);
    }
    return {walking_speed * std::cos(direction_), 0, walking_speed * std::sin(direction_)};
  }

private:
  f32 direction_;
};

void run_whole_step(Harness &harness)
{
  const Benchmark
    benchmark{"zone", "step with 500 players, 2000 props, 4000 obstacles", milliseconds_per_step, true, true};
  run_all(harness, benchmark, [](auto &engine) {
    using Body = typename std::remove_reference_t<decltype(engine)>::Body;
    add_scenery(engine);
    Random random;
    for (const ShapeKind kind : {ShapeKind::box, ShapeKind::hull}) {
      const auto shape = engine.make_shape(kind);
      for (i32 i = 0; i < 1000; i++) {
        engine.add_body(shape, place_on_terrain(random, 1), {.rotation = random.rotation()});
      }
    }

    struct Player {
      Body body;
      Walker walker;
    };

    std::vector<Player> players;
    const auto capsule = engine.make_shape(ShapeKind::capsule);
    for (i32 i = 0; i < player_count; i++) {
      const BodySettings kinematic{.type = BodyType::kinematic_body};
      players.push_back({engine.add_body(capsule, place_on_terrain(random, 1), kinematic), Walker(random)});
    }
    // Some balls never come to rest.
    std::vector<Player> balls;
    const auto ball = engine.make_shape(ShapeKind::sphere);
    for (i32 i = 0; i < 200; i++) {
      balls.push_back({engine.add_body(ball, place_on_terrain(random, 1)), Walker(random)});
    }

    f64 total = 0;
    constexpr i32 warm_up_steps = 180;
    constexpr i32 measured_steps = 120;
    for (i32 i = 0; i < warm_up_steps + measured_steps; i++) {
      for (Player &player : players) {
        engine.set_velocity(player.body, player.walker.velocity(random, engine.position_of(player.body)));
      }
      if (i % 30 == 0) {
        for (Player &player : balls) {
          engine.set_velocity(player.body, player.walker.velocity(random, engine.position_of(player.body)));
        }
      }
      const f64 start = now_in_microseconds();
      engine.step();
      total += i < warm_up_steps ? 0 : now_in_microseconds() - start;
    }
    return total / measured_steps;
  });
}

template <class Engine>
f64 time_characters(Engine &engine)
{
  add_scenery(engine);
  Random random;
  std::vector<Walker> walkers;
  for (i32 i = 0; i < player_count; i++) {
    engine.add_character(place_on_terrain(random, 0.5f));
    walkers.emplace_back(random);
  }
  engine.step();

  f64 total = 0;
  constexpr i32 warm_up_steps = 60;
  constexpr i32 measured_steps = 240;
  std::vector<Vec3> velocities(walkers.size());
  for (i32 i = 0; i < warm_up_steps + measured_steps; i++) {
    for (std::size_t k = 0; k < walkers.size(); k++) {
      velocities[k] = walkers[k].velocity(random, engine.character_position(k));
    }
    const f64 start = now_in_microseconds();
    engine.move_characters(velocities);
    total += i < warm_up_steps ? 0 : now_in_microseconds() - start;
  }
  return total / measured_steps;
}

void run_characters(Harness &harness)
{
  const Benchmark benchmark{"zone", "move 500 characters", microseconds, true};
  if (!harness.is_selected(benchmark)) {
    return;
  }
  Timing timing;
  timing.tumble = measure_engine<TumbleEngine>(harness, benchmark, [](auto &engine) {
    return time_characters(engine);
  });
#if TUMBLE_BENCHMARK_JOLT
  // Its characters are moved one by one.
  Benchmark one_thread = benchmark;
  one_thread.threaded = false;
  if (!harness.settings().tumble_only) {
    timing.jolt = measure_engine<JoltEngine>(harness, one_thread, [](auto &engine) {
      return time_characters(engine);
    });
  }
#endif
  harness.report(benchmark, timing);
}

std::vector<std::pair<Vec3, Vec3>> lines_of_sight()
{
  Random random;
  std::vector<std::pair<Vec3, Vec3>> lines;
  for (i32 i = 0; i < 1000; i++) {
    const Vec3 from = place_on_terrain(random, 1.7f);
    const f32 angle = random.between(0, 6.28f);
    lines.push_back({from, from + Vec3{40 * std::cos(angle), random.between(-1, 1), 40 * std::sin(angle)}});
  }
  return lines;
}

void run_line_of_sight(Harness &harness)
{
  const auto lines = lines_of_sight();
  const auto run = [&](const char *name, auto look) {
    run_all(harness, {"zone", name, nanoseconds}, [&](auto &engine) {
      add_scenery(engine);
      engine.step();
      f32 total = 0;
      const f64 time = time_per_call(i32(lines.size()), [&](i32 i) {
        total += f32(look(engine, lines[i].first, lines[i].second));
      });
      sink = total;
      return time;
    });
  };
  run("first hit along 40 m", [](auto &engine, Vec3 from, Vec3 to) {
    return engine.raycast(from, to);
  });
  run("line of sight over 40 m", [](auto &engine, Vec3 from, Vec3 to) {
    return engine.is_blocked(from, to);
  });
}

void run_debug_lines(Harness &harness)
{
  const auto run = [&](const char *name, const DebugOptions &options) {
    run_tumble(harness, {"zone", name, microseconds}, [&](TumbleEngine &engine) {
      add_scenery(engine);
      engine.step();
      return time_per_call(3, [&](i32) {
        sink = f32(engine.world.debug_lines(options).size());
      });
    });
  };
  run("debug lines of the whole zone", {});
  run("debug lines within 20 m", {.region = Aabb{{-20, -20, -20}, {20, 20, 20}}});
}

void run_streaming(Harness &harness)
{
  run_both(harness, {"zone", "load and unload a tile with 200 trees", microseconds}, [](auto &engine) {
    using Body = typename std::remove_reference_t<decltype(engine)>::Body;
    add_scenery(engine);
    static const Surface tile(32, 1, 1.5f);
    const BodySettings fixed{.type = BodyType::static_body};
    const auto ground = engine.make_height_field(tile);
    const auto trunk = engine.make_trunk();
    engine.step();
    return time_per_call(20, [&](i32) {
      Random random;
      std::vector<Body> bodies;
      bodies.push_back(engine.add_body(ground, {200, 0, 0}, fixed));
      for (i32 i = 0; i < 200; i++) {
        bodies.push_back(engine.add_body(trunk, {200 + random.between(-16, 16), 2, random.between(-16, 16)}, fixed));
      }
      engine.step();
      for (const Body body : bodies) {
        engine.remove(body);
      }
      engine.step();
    });
  });
}

// Dungeons that exist once per group of players.
void run_instances(Harness &harness)
{
  run_tumble(harness, {"zone", "step 200 small worlds with 20 bodies each", microseconds}, [](TumbleEngine &) {
    std::vector<std::unique_ptr<TumbleEngine>> worlds;
    for (i32 i = 0; i < 200; i++) {
      worlds.push_back(std::make_unique<TumbleEngine>());
      add_floor(*worlds.back(), 20);
      add_block(*worlds.back(), convex_kinds, {.count = 20, .per_side = 5, .spacing = 2, .bottom = 1});
    }
    return time_per_call(
      60,
      [&](i32) {
        for (const auto &world : worlds) {
          world->step();
        }
      },
      5);
  });
}

} // namespace

void run_zone(Harness &harness)
{
  run_whole_step(harness);
  run_characters(harness);
  run_line_of_sight(harness);
  run_debug_lines(harness);
  run_streaming(harness);
  run_instances(harness);
}

} // namespace benchmarks
