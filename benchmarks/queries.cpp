#include "engines.hpp"
#include "scene_parts.hpp"
#include "suites.hpp"

namespace benchmarks {
namespace {

constexpr i32 sample_count = 1000;

Benchmark query(std::string name, Unit unit = nanoseconds)
{
  return {.group = "query", .name = std::move(name), .unit = unit};
}

struct Segment {
  Vec3 from;
  Vec3 to;
};

// Rays through the crowd of add_crowd().
Segment random_segment_through_crowd(Random &random)
{
  const Vec3 from{-30, random.between(0, 30), random.between(-16, 16)};
  const Vec3 to{30, random.between(0, 30), random.between(-16, 16)};
  return {from, to};
}

void run_single_shape_rays(Harness &harness)
{
  const Surface surface(100, 1, 1);
  for (const ShapeKind kind : all_kinds) {
    run_both(harness, query(std::string("ray vs one ") + name_of(kind)), [&](auto &engine) {
      const bool is_surface = kind == ShapeKind::mesh || kind == ShapeKind::height_field;
      const auto make_shape = [&] {
        switch (kind) {
        case ShapeKind::mesh:
          return engine.make_mesh(surface);
        case ShapeKind::height_field:
          return engine.make_height_field(surface);
        default:
          return engine.make_shape(kind);
        }
      };
      const BodySettings fixed{.type = BodyType::static_body};
      const auto collider = engine.collider_of(engine.add_body(make_shape(), {}, fixed));

      const f32 half_width = is_surface ? 40.0f : 0.35f;
      const f32 height = is_surface ? 10.0f : 3.0f;
      Random random;
      std::vector<Segment> segments;
      for (i32 i = 0; i < sample_count; i++) {
        const Vec3 from{random.between(-half_width, half_width), height, random.between(-half_width, half_width)};
        const Vec3 to{random.between(-half_width, half_width), -height, random.between(-half_width, half_width)};
        segments.push_back({from, to});
      }
      i32 hit_count = 0;
      const f64 time = time_per_call(sample_count, [&](i32 i) {
        hit_count += engine.is_hit(collider, segments[i].from, segments[i].to);
      });
      sink = f32(hit_count);
      return time;
    });
  }
}

void run_point_tests(Harness &harness)
{
  for (const ShapeKind kind : convex_kinds) {
    run_both(harness, query(std::string("point in ") + name_of(kind)), [&](auto &engine) {
      const auto body = engine.add_body(engine.make_shape(kind), {}, {.type = BodyType::static_body});
      Random random;
      std::vector<Vec3> points;
      for (i32 i = 0; i < sample_count; i++) {
        points.push_back(random.point(0.6f));
      }
      i32 inside_count = 0;
      const f64 time = time_per_call(sample_count, [&](i32 i) {
        inside_count += engine.is_inside(body, points[i]);
      });
      sink = f32(inside_count);
      return time;
    });
  }
}

// Times test(a, b) for two overlapping bodies.
template <class Engine, class Test>
f64 time_pair_test(Engine &engine, ShapeKind kind_a, ShapeKind kind_b, Test &&test)
{
  const auto a = engine.add_body(engine.make_shape(kind_a), {}, {.rotation = Quat::axis_angle({1, 2, 3}, 1)});
  const auto b = engine.add_body(
    engine.make_shape(kind_b),
    {0.6f, 0.3f, 0.1f},
    {.rotation = Quat::axis_angle({3, 1, 2}, 2)});
  i32 total = 0;
  const f64 time = time_per_call(200, [&](i32) {
    total += i32(test(a, b));
  });
  sink = f32(total);
  return time;
}

void run_pair_tests(Harness &harness)
{
  for (const ShapeKind kind_a : convex_kinds) {
    for (const ShapeKind kind_b : convex_kinds) {
      if (kind_b > kind_a) {
        continue;
      }

      const std::string pair = std::string(name_of(kind_b)) + " / " + name_of(kind_a);
      run_both(harness, query("overlap test " + pair), [&](auto &engine) {
        return time_pair_test(engine, kind_a, kind_b, [&](const auto &a, const auto &b) {
          return engine.overlaps(a, b);
        });
      });
      run_both(harness, query("contact points " + pair), [&](auto &engine) {
        return time_pair_test(engine, kind_a, kind_b, [&](const auto &a, const auto &b) {
          return engine.count_contacts(a, b);
        });
      });
    }
  }
}

void run_world_queries(Harness &harness)
{
  run_all(harness, query("closest ray hit among 4000 bodies"), [](auto &engine) {
    add_crowd(engine);
    Random random;
    std::vector<Segment> segments;
    for (i32 i = 0; i < sample_count; i++) {
      segments.push_back(random_segment_through_crowd(random));
    }
    f32 total = 0;
    const f64 time = time_per_call(sample_count, [&](i32 i) {
      total += engine.raycast(segments[i].from, segments[i].to);
    });
    sink = total;
    return time;
  });

  run_both(harness, query("bodies overlapping a body among 4000", microseconds), [](auto &engine) {
    add_block(engine, ShapeKind::box, {.count = 4000, .per_side = 16, .spacing = 1.1f});
    const auto body = engine.add_body(engine.make_shape(ShapeKind::box), {0, 5, 0});
    engine.step();
    i32 total = 0;
    const auto work = [&](i32) {
      total += engine.count_overlaps(body);
    };
    const f64 time = time_per_call(5, work, 7);
    sink = f32(total);
    return time;
  });
}

// The rest is not offered by ReactPhysics3D.
void run_shape_casts(Harness &harness)
{
  const auto run_cast = [&](const char *name, const Shape &shape) {
    run_tumble(harness, query(name), [&](TumbleEngine &engine) {
      add_crowd(engine);
      Random random;
      return time_per_call(500, [&](i32) {
        const Transform start{{-30, random.between(0, 30), random.between(-16, 16)}, {}};
        const auto hit = engine.world.shape_cast(shape, start, {60, 0, 0});
        sink = hit ? hit->fraction : 1;
      });
    });
  };
  run_cast("sphere cast among 4000 bodies", Shape::sphere(0.3f));
  run_cast("box cast among 4000 bodies", Shape::box({0.3f, 0.2f, 0.4f}));
}

void run_collecting_queries(Harness &harness)
{
  run_tumble(harness, query("all hits along a ray among 4000 bodies"), [](TumbleEngine &engine) {
    add_crowd(engine);
    Random random;
    return time_per_call(500, [&](i32) {
      const Segment segment = random_segment_through_crowd(random);
      sink = f32(engine.world.raycast_all(Ray::between(segment.from, segment.to)).size());
    });
  });
  run_tumble(harness, query("colliders in a 4 m box among 4000 bodies"), [](TumbleEngine &engine) {
    add_crowd(engine);
    Random random;
    return time_per_call(500, [&](i32) {
      const Vec3 center = random.point(10) + Vec3{0, 12, 0};
      sink = f32(engine.world.overlap(Aabb{center - Vec3::splat(2), center + Vec3::splat(2)}).size());
    });
  });
  run_tumble(harness, query("visit all contacts of 4000 packed boxes", microseconds), [](TumbleEngine &engine) {
    add_pit(engine, 9);
    add_block(engine, ShapeKind::box, {.count = 4000, .per_side = 16, .spacing = 1.1f, .bottom = 1});
    for (i32 i = 0; i < 60; i++) {
      engine.step();
    }
    return time_per_call(3, [&](i32) {
      std::size_t manifold_count = 0;
      engine.world.for_each_contact([&](const ContactInfo &contact) {
        manifold_count += contact.manifolds.size();
      });
      sink = f32(manifold_count);
    });
  });
  run_tumble(harness, query("debug lines of 1000 boxes", microseconds), [](TumbleEngine &engine) {
    add_block(engine, ShapeKind::box, {.count = 1000, .per_side = 10, .spacing = 2});
    return time_per_call(3, [&](i32) {
      sink = f32(engine.world.debug_lines().size());
    });
  });
}

void run_distance(Harness &harness)
{
  run_tumble(harness, query("distance between two hulls"), [](TumbleEngine &engine) {
    const Shape hull = engine.make_shape(ShapeKind::hull);
    Random random;
    std::vector<Transform> poses;
    for (i32 i = 0; i < sample_count; i++) {
      const Vec3 position = normalize(random.point(1)) * 1.5f;
      poses.push_back({position, random.rotation()});
    }
    return time_per_call(sample_count, [&](i32 i) {
      sink = distance(hull, {}, hull, poses[i]).distance;
    });
  });
}

} // namespace

void run_queries(Harness &harness)
{
  run_single_shape_rays(harness);
  run_point_tests(harness);
  run_pair_tests(harness);
  run_world_queries(harness);
  run_shape_casts(harness);
  run_collecting_queries(harness);
  run_distance(harness);
}

} // namespace benchmarks
