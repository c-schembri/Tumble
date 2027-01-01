# A critique of ReactPhysics3D

Reviewed version: 0.10.2 (commit `7000610a`), default settings. Numbers marked **measured** come from
`benchmarks/accuracy/rp3d.cpp`; `benchmarks/accuracy/tumble.cpp` runs the same scenes on Tumble. Findings marked **from the
source** were found by reading the code and were not reproduced by a test.

## What it does well

- Small, dependency-free, readable C++ with a consistent style and good documentation comments.
- A complete feature set for games: six shape types, four joint types, triggers, sleeping, queries, debug output, profiler.
- The structure is textbook-clear: broad phase, middle phase, narrow phase, islands, solver. It is a good code base to learn from.
- Simple scenes behave: single bodies, short stacks, short chains.
- Memory goes through replaceable allocators.

## Wrong results (measured)

| Scene | Expected | ReactPhysics3D | Cause |
|---|---|---|---|
| Two-sphere dumbbell, torque about its own axis | 1.000 rad/s | 0.091 rad/s | Only the diagonal of the inertia tensor is kept. Every off-centre compound body rotates wrongly |
| Centre of mass of a tetrahedron hull | (1, 1, 1) | (0, 0, 0) | Convex meshes assume their centroid is the local origin |
| Cube hull scaled 5x along x: ray at x = 3, point at x = 3 | hit, inside | miss, outside | Scale is applied to vertices but not to the face planes |
| Spin about the intermediate axis | tumbles over | never does | No gyroscopic term |
| 10 cm box spinning at 30 rad/s on the ground | stops in about 16 steps | 1 step | Twist friction assumes a lever arm of one metre, whatever the contact size |
| 10 cm ball at 50 m/s against a 20 cm wall | stopped | passes through | No continuous collision detection |
| 4 m capsule lying on a box, ends 4 and 6 mm deep | 2 contacts | 1 contact | The parallel test is too strict, so lying capsules rock |
| Sphere against a 1.6 cm or 5 cm cube | 0% wrong overlap answers | 38% wrong | GJK uses absolute tolerances, so results depend on the unit of length. At 10 cm 5% are wrong, from 20 cm none |
| Stack of 10 boxes for 20 s | stands still | stands, but drifts 0.27 m | |
| Stack of 20 boxes for 20 s | stands still | collapses | Few iterations, corrections that fight each other |

## Suspected errors (from the source)

- `warmStart` of the contact solver applies the twist friction impulse twice.
- `RigidBody::setTransform` adds `w x (change of the centre of mass)` to the linear velocity, so teleporting a spinning body
  changes its speed.
- Ray hits on a scaled height field return a normal that was not transformed for the scale.
- Contact reduction to four points ignores the penetration depth, so the deepest point can be dropped.
- The reused separating axis of box and polyhedron tests can be stale after large rotations.
- Bodies with locked axes are treated as unlocked when effective masses are computed.
- The cone limit axis is undefined when the two axes line up.
- The inertia of a mesh or height field is `(mass, mass, mass)`, unrelated to its shape.

I also suspected a square friction cone and lost reference counts for no-collide pairs. Tests did **not** confirm either.

## Performance

- One thread and no SIMD intrinsics: a search of the sources finds no thread, SSE, AVX or NEON use.
- The solver gathers every constraint into a fresh array of large structures each step and solves them one at a time.
- Components are found through hash maps from entity to index, in inner loops.
- Every triangle near a body becomes a heap-allocated shape object each frame.
- Hull against hull runs the full separating axis test over all edge pairs: 9 us per contact, 65 us per query.
- The tree optimizes box volume, not surface area, which is what the cost of queries depends on. Pairs that both moved are
  reported twice.
- `testOverlap(body, body)` and `testCollision` walk state of the whole world, and allocators take a mutex.

## API

- Lifetime is manual and split over two factories. Shapes, meshes, height fields, bodies and joints each need the matching
  destroy call, in the right order, and stale pointers are undefined behaviour.
- Mass is not derived from colliders until `updateMassPropertiesFromColliders()` is called. Forgetting it gives a silently
  wrong body.
- Results arrive only through subclassed callback objects. Reading contacts after a step is not possible.
- Queries are not `const`, and overlap tests change internal state.
- There are eight force and torque functions, but no impulses.
- Missing: shape casts, distance queries, springs, distance joints, twist limits, cylinder and cone helpers, joints to the
  world, hit events with approach speed.
- Settings are spread over world settings, setters and per-collider materials, with surprising defaults, such as a
  bounciness of 0.5.
