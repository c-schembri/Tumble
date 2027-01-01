# Tumble

A fast 3D rigid body physics library in C++23, without dependencies. It is made for games with many players, where the
same code runs on servers and clients: it gives bit-identical results on both, moves hundreds of characters at once and
tells you exactly which bodies moved.

On one core of a Ryzen 9 9900X, a zone with 500 players, 2,000 props and 4,000 obstacles takes 2.0 ms per step, where
Jolt Physics takes 3.7 ms and ReactPhysics3D 15 ms. Moving 500 characters over it takes 0.37 ms, or 0.04 ms on 12 threads,
and a line of sight check 0.18 microseconds. [docs/RESULTS.md](docs/RESULTS.md) has all measurements, also those that
Tumble loses.

```cpp
#include <tumble>

using namespace tumble;

World world({.threads = 0}); // One per hardware thread.
world.create_static({.position = {0, -1, 0}, .shape = Shape::box({50, 1, 50})});

const Body crate = world.create_body({
  .position = {0, 5, 0},
  .shape = Shape::box({0.5f, 0.5f, 0.5f}),
  .material = {.friction = 0.6f}
});
const Body door = world.create_body({.position = {3, 1, 0}, .shape = Shape::box({0.5f, 1, 0.05f})});
world.create_hinge({
  .a = door,
  .anchor = {2.5f, 1, 0},
  .axis = {0, 1, 0},
  .limits = Range{0, radians(90)}
});

world.step(1 / 60.0f);

for (const HitEvent &hit : world.events().hits) {
  play_sound(hit.point, hit.approach_speed);
}

if (const auto hit = world.raycast(Ray::between({0, 9, 0}, {0, -9, 0}))) {
  hit->collider.body().apply_impulse({0, 50, 0});
}
```

[examples/crate_and_door.cpp](examples/crate_and_door.cpp) is a complete program, and
[examples/game_server.cpp](examples/game_server.cpp) a small server that keeps a client up to date.

- Shapes are values. Copy them, reuse them, forget them.
- Options are named. Give what matters, in the order in which they are declared, and leave out the rest.
- Bodies, colliders and joints are small handles that know when their object is gone.
- Mass, centre of mass and inertia follow from the colliders. Override them if you want to.
- Events are lists you read after `step()`. No callback classes.

A body can have several shapes, each with its own place and material:

```cpp
const Body hammer = world.create_body({
  .position = {0, 2, 0},
  .colliders = {
    {.shape = Shape::cylinder(0.03f, 0.3f), .material = {.density = 700}},
    {.shape = Shape::box({0.1f, 0.05f, 0.05f}), .local = {{0, 0.3f, 0}, {}}, .material = {.density = 7800}}
  }
});
```

## Characters

A character is a plain value, not a body. Set its velocity and move it. It climbs stairs, follows slopes, slides along
walls and stands on moving ground.

```cpp
CharacterState player{.position = spawn_point};

player.velocity.x = input.x * 5;
player.velocity.z = input.z * 5;
if (!player.on_ground) {
  player.velocity.y -= 9.81f * time_step;
} else {
  player.velocity.y = input.jump ? 5.0f : 0.0f;
}
player = world.move_character({.height = 1.9f}, player, time_step);
```

The same move in the same world always gives the same result, so a client can predict its own player and replay its moves
after a correction. `World::move_characters()` moves many of them on all threads of the world.

## Networking

```cpp
server.step(time_step);
for (const Body &body : server.events().bodies_moved) {
  send(body.user_data().id(), body.motion());
}

// On the client:
body.set_motion(motion);
```

`Events::bodies_moved` holds only bodies that were awake. `Events::bodies_fell_asleep` tells which poses are final.

Two worlds that are built and stepped alike stay bit-identical, whatever the number of threads, the operating system
(Windows, Linux) and the compiler (Clang, GCC, MSVC). Both must be built with the same `TUMBLE_AVX2` setting, because
processors without FMA round differently. If your own code computes what goes into the world, compile that with
`-ffp-contract=off` too, and avoid `std::sin()` and its like, which differ between standard libraries. Call `step()` with
the same time every time.

## Drawing

Games draw more often than they step. Keep the poses of the last two steps and blend them:

```cpp
draw(crate_model, lerp(previous_pose, body.transform(), time_since_step / time_step));
```

`World::debug_lines()` shows what the simulation sees. In a large world, ask only for what is close:

```cpp
const Aabb region{player.position - Vec3::splat(20), player.position + Vec3::splat(20)};
for (const DebugLine &line : world.debug_lines({.region = region, .mask = obstacle_category})) {
  draw_line(line.a, line.b, line.color);
}
```

## Threads

`WorldOptions::threads` is 1 unless you change it. A server with many zones gets the most out of its processor with one
single-threaded world per zone and as many zones at once as it has cores. For one big world, start with 4 to 6 threads:
more help only with thousands of awake bodies, and less so on processors whose cores are split into clusters.

## Features

Shapes: sphere, capsule, box, convex hull (also cylinder and cone), triangle mesh, height field, all scalable.
Joints: fixed, ball with cone and twist limits, hinge, slider and distance, with limits, motors and springs.
Static, kinematic and dynamic bodies, compound bodies, triggers, filters, axis locks, sleeping, continuous collision.
Character movement with stairs, slopes and moving ground.
Queries: ray casts, lines of sight, shape casts, overlaps, points, distances, contact points. They are const and may run on many threads
at once. Contact, trigger, hit and movement events. Debug lines.

## Errors

Tumble doesn't throw, and builds without exceptions.

Shapes made from data can fail because of the data, so `Shape::hull()`, `mesh()`, `height_field()` and `scaled()` return a
`Result<Shape>`, a `std::expected` with a `std::error_code`:

```cpp
const auto hull = Shape::hull(points);
if (!hull) {
  return report_error(hull); // tumble.shape: ...
}
world.create_body({.shape = *hull});
```

Mistakes in the calling code, such as using the handle of a destroyed body, a negative radius or changing a world during
`step()`, print a message that names the mistake and abort. So does running out of memory. A game without a console can
take the message itself:

```cpp
set_contract_handler([](const char *reason, std::source_location location) {
  write_crash_report(reason, location.file_name(), location.line());
});
```

The program still aborts when the handler returns.

With `TUMBLE_AVX2` on, Tumble needs a processor with AVX2 and FMA. Older ones and some cheap ones lack them, and the
program would crash there without a reason. Check first in programs that you give to others:

```cpp
if (!is_cpu_supported()) {
  show_message("This game needs a processor with AVX2.");
  return 1;
}
```

## Building

Needs CMake 3.25 and a C++23 compiler and standard library with `<expected>`.

```
cmake --preset windows
cmake --build --preset release
ctest --preset release
```

`CMakePresets.json` also has presets for clang-cl (`windows-clang`), a build without AVX2 (`windows-scalar`),
AddressSanitizer (`asan`) and Linux. Tests use doctest, which CMake downloads.

To use Tumble from another CMake project, fetch a release and link it:

```cmake
include(FetchContent)
FetchContent_Declare(tumble GIT_REPOSITORY https://github.com/c-schembri/Tumble.git GIT_TAG v0.4.0)
FetchContent_MakeAvailable(tumble)
target_link_libraries(game PRIVATE tumble::tumble)
```

`add_subdirectory()` works as well, and so does installing it and calling `find_package(tumble)`. As part of another
project, Tumble leaves the build type alone and adds no install rules. Choose an optimized build type there.

| Option | Default | |
|---|---|---|
| `TUMBLE_AVX2` | ON | Compile for AVX2 and FMA. Turn off for older or non-x86 processors |
| `TUMBLE_INSTALL` | ON, or OFF inside another project | Install rules |
| `TUMBLE_BUILD_TESTS` | OFF | Correctness tests |
| `TUMBLE_BUILD_BENCHMARKS` | OFF | `tumble_bench` and `tumble_accuracy` |
| `TUMBLE_BUILD_EXAMPLES` | OFF | Examples |
| `TUMBLE_ENABLE_ASAN` | OFF | AddressSanitizer, for Tumble and its users |
| `TUMBLE_RP3D_DIR`, `TUMBLE_RP3D_LIB` | | Sources and library of a ReactPhysics3D build to compare with |
| `TUMBLE_JOLT_DIR` | | Sources of Jolt Physics to compare with |

Tested on Windows with MSVC and clang-cl, and on Linux with GCC 15 and Clang 21. It has not been built on macOS or ARM.

## Layout

| Directory | Contents |
|---|---|
| `include/tumble`, `umbrella` | The public headers. `#include <tumble>` includes all of them |
| `src/core` | SIMD vectors, threads, memory and the bounding volume tree |
| `src/geometry` | Shapes, mass, ray casts, distances and sweeps |
| `src/contacts` | Contact points between pairs of shapes |
| `src/world` | Bodies, colliders, joints and contacts, the phases of a step, and queries |
| `src/solver` | The constraint solver, which handles eight constraints at a time |
| `tests`, `benchmarks`, `examples` | `benchmarks/accuracy` compares the simulation with what physics expects |

[docs/CRITIQUE.md](docs/CRITIQUE.md) is the review of ReactPhysics3D that Tumble grew out of.

## Limits

- Single precision only. ReactPhysics3D can be compiled for doubles; keep worlds within a few kilometres of the origin.
- Debug output has lines, not filled triangles. There is no logger and no built-in profiler beyond `World::stats()`.
- Contacts are slightly soft. A stack of 20 one-metre boxes settles 0.14 m. Stacks of more than about 24 such boxes
  buckle at the default 4 substeps.
- Very small objects need more substeps: 1 cm cubes stack 3 to 4 high by default, 5 high with 8 substeps.
- Hulls keep at most 128 vertices. Two meshes or height fields do not collide with each other.
- Contradictory setups, such as joints violated by many metres, stay finite but can be thrown around.

## License

[MIT](LICENSE).
