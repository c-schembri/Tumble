#pragma once

#include <tumble/shape.hpp>

namespace tumble {

/// Distance from the centre of a shape to its closest surface. Very large for meshes and height fields.
f32 thickness_of(const Shape &shape);

/// Distance from `origin` to the farthest point of a shape.
f32 reach_of(const Shape &shape, const Transform &pose, Vec3 origin);

} // namespace tumble
