#pragma once

#include "geometry/surface.hpp"
#include <optional>

namespace tumble {

/// Both take the ray in the space of the shape.
std::optional<ShapeHit> raycast_mesh(const Ray &ray, const detail::MeshData &mesh);
std::optional<ShapeHit> raycast_height_field(const Ray &ray, const detail::HeightFieldData &field);

} // namespace tumble
