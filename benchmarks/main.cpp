#include "suites.hpp"
#include <cstdlib>
#include <string_view>
#include <thread>

// Benchmarks of every operation, next to ReactPhysics3D when it is available (see TUMBLE_RP3D_DIR in CMakeLists.txt).
//
//   tumble_bench [filter] [--threads N] [--csv] [--tumble-only]
//
// Each scene is written once and runs on both engines through a thin adapter, so both simulate the same thing with
// their default solver settings. Sleeping is off unless a scene is about sleeping.
int main(int argc, char **argv)
{
  benchmarks::Settings settings;
  // Hardware threads that share a core don't help.
  settings.threads = std::max(1, int(std::thread::hardware_concurrency()) / 2);
  for (int i = 1; i < argc; i++) {
    const std::string_view argument = argv[i];
    if (argument == "--threads" && i + 1 < argc) {
      i++;
      settings.threads = std::atoi(argv[i]);
    } else if (argument == "--csv") {
      settings.csv = true;
    } else if (argument == "--tumble-only") {
      settings.tumble_only = true;
    } else {
      settings.filter = argument;
    }
  }

  benchmarks::Harness harness(settings);
  benchmarks::run_scenes(harness);
  benchmarks::run_contact_pairs(harness);
  benchmarks::run_joints(harness);
  benchmarks::run_lifecycle(harness);
  benchmarks::run_body_access(harness);
  benchmarks::run_queries(harness);
  benchmarks::run_zone(harness);
}
