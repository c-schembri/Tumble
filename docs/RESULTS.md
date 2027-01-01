# Results

## Performance

Tumble, ReactPhysics3D 0.10.2 (RP3D) and Jolt Physics 5.7 (commit `cf16769b`) on a Ryzen 9 9900X with 12 cores and
Windows 11. Everything was compiled with clang-cl, Release and AVX2. Each value is the median of three runs of
`tumble_bench`. Columns without a number of threads use one thread. "-" means that the library has no such operation,
that the benchmark doesn't measure it there, or that threads do not apply.

The rays and debug lines of the zone were measured with version 0.3.0, everything else with 0.2.0. Comparing the two
versions directly showed no difference beyond noise in the other operations that 0.3.0 touched.

How to read the numbers:

- All libraries run with their default solver settings, which do not do the same amount of work or reach the same
  accuracy. Jolt is built without its option for cross-platform determinism; Tumble is always deterministic.
- Sleeping is off unless a scene is about sleeping.
- Values for one thread mostly vary by less than 10% between runs. Those for 12 threads vary by up to 50% in scenes that
  take less than a millisecond.
- The pile of hulls is chaotic: moving its bodies by 10 micrometres changes Tumble's time between 1.17 and 1.46 ms.
- These are benchmarks of the library by its authors. Measure your own scene before you decide.

### A zone of an online game

| Operation | Unit | RP3D | Jolt | Tumble | vs RP3D | vs Jolt | Jolt, 12 threads | Tumble, 12 threads | vs Jolt |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| step with 500 players, 2000 props, 4000 obstacles | ms/step | 15.3 | 3.66 | **2.01** | 7.6x | 1.8x | 0.701 | **0.648** | 1.1x |
| move 500 characters | us | - | 1888 | **366** | - | 5.2x | - | **40.5** | - |
| first hit along 40 m | ns | 4540 | 450 | **272** | 16.7x | 1.7x | - | - | - |
| line of sight over 40 m | ns | 2231 | 412 | **182** | 12.3x | 2.3x | - | - | - |
| debug lines of the whole zone | us | - | - | **19308** | - | - | - | - | - |
| debug lines within 20 m | us | - | - | **816** | - | - | - | - | - |
| load and unload a tile with 200 trees | us | 538 | - | **78.7** | 6.8x | - | - | - | - |
| step 200 small worlds with 20 bodies each | us | - | - | **1124** | - | - | - | - | - |

### Whole scenes

| Operation | Unit | RP3D | Jolt | Tumble | vs RP3D | vs Jolt | Jolt, 12 threads | Tumble, 12 threads | vs Jolt |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| pile of 1500 spheres | ms/step | 2.52 | 2.64 | **0.746** | 3.4x | 3.5x | 1.85 | **0.5** | 3.7x |
| pile of 1500 capsules | ms/step | 5.52 | 3.93 | **0.95** | 5.8x | 4.1x | 2.32 | **0.418** | 5.6x |
| pile of 1500 boxes | ms/step | 3.59 | 2.32 | **0.911** | 3.9x | 2.6x | 1.47 | **0.507** | 2.9x |
| pile of 1500 hulls (20 vertices) | ms/step | 5.75 | 3.56 | **1.35** | 4.3x | 2.6x | 1.95 | **0.525** | 3.7x |
| pile of 10000 mixed shapes | ms/step | 54.6 | 49.2 | **21.1** | 2.6x | 2.3x | 13.1 | **3.93** | 3.3x |
| 1500 mixed shapes on a mesh (20k triangles) | ms/step | 7.22 | 3.39 | **1.59** | 4.5x | 2.1x | 1.79 | **0.558** | 3.2x |
| 1500 mixed shapes on a height field (100x100) | ms/step | 11.2 | 3.5 | **1.61** | 6.9x | 2.2x | 1.84 | **0.583** | 3.2x |
| pyramid of 820 boxes | ms/step | 2.26 | 1.29 | **0.461** | 4.9x | 2.8x | 0.969 | **0.277** | 3.5x |
| 200 stacks of 8 boxes | ms/step | 2.11 | 1.26 | **0.368** | 5.7x | 3.4x | 0.433 | **0.223** | 1.9x |
| 4000 free bodies, no contacts | ms/step | 1.96 | 0.576 | **0.459** | 4.3x | 1.3x | 0.723 | **0.185** | 3.9x |
| 4000 sleeping bodies | ms/step | 0.007 | 0.001 | **<0.001** | - | - | - | - | - |
| 1000 kinematic boxes pushing 1000 spheres | ms/step | 1.86 | 1.31 | **0.488** | 3.8x | 2.7x | 0.547 | **0.268** | 2.0x |
| 1000 bodies inside triggers | ms/step | 0.425 | 0.143 | **0.075** | 5.7x | 1.9x | 0.17 | **0.041** | 4.1x |

### One simulated contact, by shape pair

| Operation | Unit | RP3D | Jolt | Tumble | vs RP3D | vs Jolt |
|---|---|---:|---:|---:|---:|---:|
| sphere on sphere | ns/contact | 670 | 252 | **188** | 3.6x | 1.3x |
| sphere on capsule | ns/contact | 685 | 260 | **195** | 3.5x | 1.3x |
| capsule on capsule | ns/contact | 726 | 264 | **231** | 3.1x | 1.1x |
| sphere on box | ns/contact | 777 | 276 | **205** | 3.8x | 1.3x |
| capsule on box | ns/contact | 891 | 283 | **262** | 3.4x | 1.1x |
| box on box | ns/contact | 1395 | 631 | **435** | 3.2x | 1.5x |
| sphere on hull | ns/contact | 1003 | 631 | **381** | 2.6x | 1.7x |
| capsule on hull | ns/contact | 1397 | 741 | **531** | 2.6x | 1.4x |
| box on hull | ns/contact | 1152 | 1029 | **577** | 2.0x | 1.8x |
| hull on hull | ns/contact | 8819 | 1231 | **680** | 13.0x | 1.8x |
| sphere on mesh | ns/contact | 2484 | 451 | **410** | 6.1x | 1.1x |
| capsule on mesh | ns/contact | 2838 | 645 | **538** | 5.3x | 1.2x |
| box on mesh | ns/contact | 5462 | 1690 | **1509** | 3.6x | 1.1x |
| hull on mesh | ns/contact | 5770 | 3564 | **1340** | 4.3x | 2.7x |
| sphere on height field | ns/contact | 6255 | 450 | **465** | 13.5x | 1.0x |
| capsule on height field | ns/contact | 5377 | 521 | **580** | 9.3x | 0.9x |
| box on height field | ns/contact | 9148 | 1719 | **1551** | 5.9x | 1.1x |
| hull on height field | ns/contact | 9167 | 3582 | **1368** | 6.7x | 2.6x |

### One simulated joint

| Operation | Unit | RP3D | Jolt | Tumble | vs RP3D | vs Jolt | Jolt, 12 threads | Tumble, 12 threads | vs Jolt |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| ball joint | ns/joint | 781 | 556 | **281** | 2.8x | 2.0x | 240 | **180** | 1.3x |
| ball joint + cone limit | ns/joint | 855 | 753 | **287** | 3.0x | 2.6x | 251 | **180** | 1.4x |
| hinge | ns/joint | 1117 | 816 | **297** | 3.8x | 2.7x | 252 | **177** | 1.4x |
| hinge + limits + motor | ns/joint | 1158 | 995 | **310** | 3.7x | 3.2x | 282 | **202** | 1.4x |
| slider | ns/joint | 1037 | 258 | **273** | 3.8x | 0.9x | 214 | **160** | 1.3x |
| slider + limits + motor | ns/joint | 1125 | 942 | **302** | 3.7x | 3.1x | 269 | **187** | 1.4x |
| fixed joint | ns/joint | 866 | 775 | **253** | 3.4x | 3.1x | 260 | **220** | 1.2x |
| distance joint | ns/joint | - | - | **295** | - | - | - | **201** | - |

### Creating and destroying

| Operation | Unit | RP3D | Tumble | vs RP3D |
|---|---|---:|---:|---:|
| create + destroy world | us | 30.1 | **0.14** | 215x |
| create + destroy body with sphere | us | 1.05 | **0.324** | 3.2x |
| create + destroy body with box | us | 1.08 | **0.352** | 3.1x |
| create + destroy body with hull | us | 1.08 | **0.453** | 2.4x |
| create + destroy ball joint | us | 0.195 | **0.069** | 2.8x |
| create + destroy ball joint + cone limit | us | 0.241 | **0.07** | 3.4x |
| create + destroy hinge | us | 0.22 | **0.073** | 3.0x |
| create + destroy hinge + limits + motor | us | 0.217 | **0.073** | 3.0x |
| create + destroy slider | us | 0.218 | **0.075** | 2.9x |
| create + destroy slider + limits + motor | us | 0.217 | **0.074** | 2.9x |
| create + destroy fixed joint | us | 0.198 | **0.066** | 3.0x |
| create + destroy distance joint | us | - | **0.07** | - |
| create sphere shape | ns | 29.4 | **1.4** | 21x |
| create capsule shape | ns | 26.8 | **1.8** | 14.9x |
| create box shape | ns | 28.4 | **2.6** | 10.9x |
| create convex hull with 20 points | us | 36.4 | **21.9** | 1.7x |
| create convex hull with 100 points | us | 277 | **103** | 2.7x |
| create triangle mesh with 20k triangles | ms | 3.52 | **2.67** | 1.3x |
| create height field with 100x100 cells | ms | 0.009 | **0.032** | 0.3x |

### Body operations

| Operation | Unit | RP3D | Tumble | vs RP3D |
|---|---|---:|---:|---:|
| move to another place | ns | 252 | **58.4** | 4.3x |
| apply force | ns | 8.2 | **4.7** | 1.7x |
| set velocity | ns | 7.8 | **6.6** | 1.2x |
| read position | ns | 3.4 | **3.8** | 0.9x |
| apply impulse at point | ns | - | **11.7** | - |

### Queries

| Operation | Unit | RP3D | Jolt | Tumble | vs RP3D | vs Jolt |
|---|---|---:|---:|---:|---:|---:|
| ray vs one sphere | ns | 40.3 | - | **22.9** | 1.8x | - |
| ray vs one capsule | ns | 45.6 | - | **36.6** | 1.2x | - |
| ray vs one box | ns | 35.6 | - | **19.9** | 1.8x | - |
| ray vs one hull | ns | 151 | - | **64.8** | 2.3x | - |
| ray vs one mesh | ns | 636 | - | **132** | 4.8x | - |
| ray vs one height field | ns | 1790 | - | **120** | 14.9x | - |
| point in sphere | ns | 32.8 | - | **13.1** | 2.5x | - |
| point in capsule | ns | 29.6 | - | **11.3** | 2.6x | - |
| point in box | ns | 27.1 | - | **8.5** | 3.2x | - |
| point in hull | ns | 73 | - | **18.8** | 3.9x | - |
| overlap test sphere / sphere | ns | 140 | - | **89** | 1.6x | - |
| contact points sphere / sphere | ns | 353 | - | **172** | 2.1x | - |
| overlap test sphere / capsule | ns | 151 | - | **97.5** | 1.5x | - |
| contact points sphere / capsule | ns | 350 | - | **190** | 1.8x | - |
| overlap test capsule / capsule | ns | 166 | - | **119** | 1.4x | - |
| contact points capsule / capsule | ns | 167 | - | **125** | 1.3x | - |
| overlap test sphere / box | ns | 428 | - | **100** | 4.3x | - |
| contact points sphere / box | ns | 629 | - | **208** | 3.0x | - |
| overlap test capsule / box | ns | 817 | - | **112** | 7.3x | - |
| contact points capsule / box | ns | 1041 | - | **350** | 3.0x | - |
| overlap test box / box | ns | 4244 | - | **121** | 35x | - |
| contact points box / box | ns | 4645 | - | **294** | 15.8x | - |
| overlap test sphere / hull | ns | 394 | - | **357** | 1.1x | - |
| contact points sphere / hull | ns | 601 | - | **467** | 1.3x | - |
| overlap test capsule / hull | ns | 544 | - | **417** | 1.3x | - |
| contact points capsule / hull | ns | 987 | - | **551** | 1.8x | - |
| overlap test box / hull | ns | 16036 | - | **305** | 53x | - |
| contact points box / hull | ns | 16246 | - | **596** | 27x | - |
| overlap test hull / hull | ns | 66103 | - | **337** | 196x | - |
| contact points hull / hull | ns | 65989 | - | **615** | 107x | - |
| closest ray hit among 4000 bodies | ns | 1652 | 319 | **267** | 6.2x | 1.2x |
| bodies overlapping a body among 4000 | us | 350 | - | **0.82** | 427x | - |
| sphere cast among 4000 bodies | ns | - | - | **1207** | - | - |
| box cast among 4000 bodies | ns | - | - | **1484** | - | - |
| all hits along a ray among 4000 bodies | ns | - | - | **892** | - | - |
| colliders in a 4 m box among 4000 bodies | ns | - | - | **751** | - | - |
| visit all contacts of 4000 packed boxes | us | - | - | **218** | - | - |
| debug lines of 1000 boxes | us | - | - | **72.9** | - | - |
| distance between two hulls | ns | - | - | **286** | - | - |

### Where Tumble is not faster

- Capsules on a height field cost about 10% more than with Jolt, spheres about the same.
- Plain sliders on one thread cost about 6% more than with Jolt.
- The step of the game zone on 12 threads is less than 10% faster than Jolt's, within the noise. On one thread it is
  1.8 times as fast.
- Creating a height field takes 0.03 ms instead of ReactPhysics3D's 0.01 ms, because Tumble classifies every edge so that
  objects do not catch on seams.
- Reading a position takes as long as with ReactPhysics3D. Handles are checked on every use.

Below about 2,000 awake bodies, 4 to 6 threads do as well as 12 or better. This processor has two clusters of 6 cores, and
passing data between them is slow: one look at the phases of the zone step gave 0.59 ms with 6 threads and 0.66 to 0.75 ms
with 8 to 24.

## Correctness

`benchmarks/accuracy/tumble.cpp` and `benchmarks/accuracy/rp3d.cpp` run the same scenes:

| Scene | Expected | ReactPhysics3D | Tumble |
|---|---|---|---|
| Dumbbell spun about its own axis | 1.000 rad/s | 0.091 | 1.000 |
| Centre of mass of a tetrahedron hull | (1, 1, 1) | (0, 0, 0) | (1, 1, 1) |
| Cube hull scaled 5x: ray and point at x = 3 | hit, inside | miss, outside | hit, inside |
| Spinning 10 cm box stops after | ~16 steps | 1 | 16 |
| Intermediate-axis spin | tumbles over | never | tumbles over |
| 10 cm ball at 50 m/s against a 20 cm wall | stopped | passes through | stopped |
| Lying capsule | 2 contacts | 1 | 2 |
| Sphere against 1.6 / 5 / 10 cm cube, wrong overlap answers | 0% | 38 / 38 / 5% | 0 / 0 / 0% |
| 10 boxes for 20 s: height of the top box, drift | 9.5 m, 0 | 9.42 m, 0.27 m | 9.44 m, 0.002 m |
| 20 boxes for 20 s: height of the top box, drift | 19.5 m, 0 | 0.49 m (collapsed) | 19.36 m, 0.008 m |

A 60-link chain that falls like a whip was a draw at default settings when an earlier version was
measured: the largest joint gap was 0.12 m in both.
