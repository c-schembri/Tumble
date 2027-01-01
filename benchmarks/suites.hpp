#pragma once

#include "harness.hpp"

namespace benchmarks {

/// Whole steps of large scenes.
void run_scenes(Harness &harness);

/// The full cost of one simulated contact of each pair of shapes.
void run_contact_pairs(Harness &harness);

/// The full cost of one simulated joint of each type.
void run_joints(Harness &harness);

/// Creating and destroying worlds, bodies, joints and shapes.
void run_lifecycle(Harness &harness);

/// Reading and changing bodies between steps.
void run_body_access(Harness &harness);

void run_queries(Harness &harness);

/// What the server of an online game does.
void run_zone(Harness &harness);

} // namespace benchmarks
