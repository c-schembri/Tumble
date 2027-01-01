#pragma once

#include "tumble_engine.hpp"
#if TUMBLE_BENCHMARK_RP3D
#include "rp3d_engine.hpp"
#endif
#if TUMBLE_BENCHMARK_JOLT
#include "jolt_engine.hpp"
#endif

namespace benchmarks {

// measure(engine) gets a new engine with an empty world and returns microseconds.
template <class Engine, class Measure>
ThreadTimes measure_engine(const Harness &harness, const Benchmark &benchmark, Measure &&measure)
{
  ThreadTimes times;
  const f64 scale = benchmark.unit.per_microsecond;
  {
    Engine engine(1, benchmark.sleeping);
    times.one = measure(engine) * scale;
  }
  const i32 threads = harness.settings().threads;
  if (benchmark.threaded && threads > 1) {
    Engine engine(threads, benchmark.sleeping);
    times.many = measure(engine) * scale;
  }
  return times;
}

/// Measures something that only Tumble offers.
template <class Measure>
void run_tumble(Harness &harness, const Benchmark &benchmark, Measure &&measure)
{
  if (harness.is_selected(benchmark)) {
    harness.report(benchmark, {.tumble = measure_engine<TumbleEngine>(harness, benchmark, measure)});
  }
}

template <class Measure>
Timing measure_both(const Harness &harness, const Benchmark &benchmark, Measure &&measure)
{
  Timing timing;
#if TUMBLE_BENCHMARK_RP3D
  if (!harness.settings().tumble_only) {
    Rp3dEngine engine(1, benchmark.sleeping);
    timing.rp3d = measure(engine) * benchmark.unit.per_microsecond;
  }
#endif
  timing.tumble = measure_engine<TumbleEngine>(harness, benchmark, measure);
  return timing;
}

/// Measures the same on Tumble and ReactPhysics3D that is available.
template <class Measure>
void run_both(Harness &harness, const Benchmark &benchmark, Measure &&measure)
{
  if (!harness.is_selected(benchmark)) {
    return;
  }

  harness.report(benchmark, measure_both(harness, benchmark, measure));
}

/// Measures the same on every engine that is available.
template <class Measure>
void run_all(Harness &harness, const Benchmark &benchmark, Measure &&measure)
{
  if (!harness.is_selected(benchmark)) {
    return;
  }

  Timing timing = measure_both(harness, benchmark, measure);
#if TUMBLE_BENCHMARK_JOLT
  if (!harness.settings().tumble_only) {
    timing.jolt = measure_engine<JoltEngine>(harness, benchmark, measure);
  }
#endif
  harness.report(benchmark, timing);
}

} // namespace benchmarks
