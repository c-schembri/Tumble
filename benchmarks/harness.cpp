#include "harness.hpp"
#include <cstdio>

namespace benchmarks {
namespace {

std::string format_time(f64 time)
{
  if (time < 0) {
    return "-";
  }

  // Three or four significant digits.
  int decimals = 0;
  if (time < 10) {
    decimals = 3;
  } else if (time < 100) {
    decimals = 2;
  }
  char text[32];
  std::snprintf(text, sizeof text, "%.*f", decimals, time);
  return text;
}

// How much faster Tumble is.
std::string format_speedup(f64 other, f64 tumble)
{
  if (other <= 0 || tumble <= 0) {
    return "-";
  }
  char text[32];
  std::snprintf(text, sizeof text, "%.1fx", other / tumble);
  return text;
}

} // namespace

void Harness::print_header()
{
  if (has_header_) {
    return;
  }
  has_header_ = true;
  const i32 threads = settings_.threads;
  if (settings_.csv) {
    std::printf("group,name,unit,rp3d,jolt 1t,jolt %dt,tumble 1t,tumble %dt\n", threads, threads);
    return;
  }
  std::printf("Columns with \"x\" show how much faster Tumble is. %dt means %d threads.\n\n", threads, threads);
  std::printf(
    "| %-46s | %-10s | tumble 1t | %8s | %6s | %8s | %6s | tumble %dt | Jolt %dt | %6s |\n",
    "",
    "unit",
    "RP3D",
    "x",
    "Jolt 1t",
    "x",
    threads,
    threads,
    "x");
  std::puts("|---|---|---:|---:|---:|---:|---:|---:|---:|---:|");
}

void Harness::report(const Benchmark &benchmark, const Timing &timing)
{
  print_header();
  const ThreadTimes &tumble = timing.tumble;
  const ThreadTimes &jolt = timing.jolt;
  if (settings_.csv) {
    std::printf(
      "%s,%s,%s,%s,%s,%s,%s,%s\n",
      benchmark.group.c_str(),
      benchmark.name.c_str(),
      benchmark.unit.name,
      format_time(timing.rp3d).c_str(),
      format_time(jolt.one).c_str(),
      format_time(jolt.many).c_str(),
      format_time(tumble.one).c_str(),
      format_time(tumble.many).c_str());
  } else {
    std::printf(
      "| %-46s | %-10s | %9s | %8s | %6s | %8s | %6s | %10s | %8s | %6s |\n",
      benchmark.name.c_str(),
      benchmark.unit.name,
      format_time(tumble.one).c_str(),
      format_time(timing.rp3d).c_str(),
      format_speedup(timing.rp3d, tumble.one).c_str(),
      format_time(jolt.one).c_str(),
      format_speedup(jolt.one, tumble.one).c_str(),
      format_time(tumble.many).c_str(),
      format_time(jolt.many).c_str(),
      format_speedup(jolt.many, tumble.many).c_str());
  }
  std::fflush(stdout);
}

} // namespace benchmarks
