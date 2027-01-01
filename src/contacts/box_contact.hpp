#pragma once

#include "contacts/manifold.hpp"

namespace tumble {

bool boxes_overlap(Vec3 half_a, Vec3 half_b, const Transform &b_to_a);

LocalManifold collide_boxes(Vec3 half_a, Vec3 half_b, const Transform &b_to_a, f32 margin);

} // namespace tumble
