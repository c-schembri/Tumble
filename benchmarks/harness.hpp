#pragma once

#include <tumble/types.hpp>
#include <algorithm>
#include <chrono>
#include <string>
#include <vector>

namespace benchmarks {

using namespace tumble;

/// Results are written here so that the compiler cannot drop the work that made them.
inline volatile f32 sink;

inline f64 now_in_microseconds()
{
  return std::chrono::duration<f64, std::micro>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

/// Median time of work(i) for i in [0, calls), in microseconds.
template <class Work>
f64 time_per_call(i32 calls, Work &&work, std::size_t batches = 15)
{
  std::vector<f64> times;
  for (std::size_t batch = 0; batch < batches; batch++) {
    const f64 start = now_in_microseconds();
    for (i32 i = 0; i < calls; i++) {
      work(i);
    }
    times.push_back((now_in_microseconds() - start) / calls);
  }
  const auto middle = times.begin() + std::ptrdiff_t(batches / 2);
  std::nth_element(times.begin(), middle, times.end());
  return *middle;
}

/// What a result is reported in, and how many of these a microsecond has.
struct Unit {
  const char *name;
  f64 per_microsecond;
};

inline constexpr Unit milliseconds{"ms", 1e-3};
inline constexpr Unit microseconds{"us", 1};
inline constexpr Unit nanoseconds{"ns", 1e3};
inline constexpr Unit milliseconds_per_step{"ms/step", 1e-3};
// For steps that handle a thousand of these.
inline constexpr Unit nanoseconds_per_contact{"ns/contact", 1};
inline constexpr Unit nanoseconds_per_joint{"ns/joint", 1};

struct Benchmark {
  std::string group;
  std::string name;
  Unit unit;
  /// Also measure with several threads.
  bool threaded = false;
  bool sleeping = false;
};

struct Settings {
  /// Only benchmarks whose "group/name" contains this run.
  std::string filter;
  i32 threads = 1;
  bool csv = false;
  /// Leave the other engines out.
  bool tumble_only = false;
};

/// Times in the unit of the benchmark. Negative ones were not measured.
struct ThreadTimes {
  f64 one = -1;
  f64 many = -1;
};

struct Timing {
  /// ReactPhysics3D has no threads.
  f64 rp3d = -1;
  ThreadTimes jolt{};
  ThreadTimes tumble{};
};

/// Runs benchmarks and prints a table row for each.
class Harness {
public:
  explicit Harness(Settings settings) : settings_(std::move(settings))
  {
  }

  const Settings &settings() const
  {
    return settings_;
  }

  bool is_selected(const Benchmark &benchmark) const
  {
    return (benchmark.group + "/" + benchmark.name).find(settings_.filter) != std::string::npos;
  }

  void report(const Benchmark &benchmark, const Timing &timing);

private:
  void print_header();

  Settings settings_;
  bool has_header_ = false;
};

} // namespace benchmarks
