#include "engines.hpp"
#include "scene_parts.hpp"
#include "suites.hpp"

namespace benchmarks {

void run_joints(Harness &harness)
{
  for (const JointKind kind : joint_kinds) {
    const Benchmark benchmark{.group = "joint", .name = name_of(kind), .unit = nanoseconds_per_joint, .threaded = true};
    const auto measure = [&](auto &engine) {
      // 100 hanging bridges of 10 links.
      const auto link = engine.make_box({0.4f, 0.1f, 0.2f});
      const auto post = engine.make_box({0.1f, 0.1f, 0.1f});
      for (i32 bridge = 0; bridge < 100; bridge++) {
        const Vec3 start{f32(bridge % 10) * 14, 0, f32(bridge / 10) * 3};
        auto last = engine.add_body(post, start, {.type = BodyType::static_body});
        for (i32 i = 0; i < 10; i++) {
          const auto next = engine.add_body(link, start + Vec3{0.5f + f32(i), 0, 0});
          engine.add_joint(kind, last, next, start + Vec3{f32(i), 0, 0});
          last = next;
        }
      }
      return time_per_step(engine, 30, 100);
    };
    if (kind == JointKind::distance) {
      run_tumble(harness, benchmark, measure);
    } else {
      run_all(harness, benchmark, measure);
    }
  }
}

} // namespace benchmarks
