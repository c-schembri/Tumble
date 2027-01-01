#include "scene.hpp"

namespace benchmarks {

const char *name_of(ShapeKind kind)
{
  switch (kind) {
  case ShapeKind::sphere:
    return "sphere";
  case ShapeKind::capsule:
    return "capsule";
  case ShapeKind::box:
    return "box";
  case ShapeKind::hull:
    return "hull";
  case ShapeKind::mesh:
    return "mesh";
  case ShapeKind::height_field:
    return "height field";
  }
  return "";
}

const char *name_of(JointKind kind)
{
  switch (kind) {
  case JointKind::ball:
    return "ball joint";
  case JointKind::ball_with_cone:
    return "ball joint + cone limit";
  case JointKind::hinge:
    return "hinge";
  case JointKind::driven_hinge:
    return "hinge + limits + motor";
  case JointKind::slider:
    return "slider";
  case JointKind::driven_slider:
    return "slider + limits + motor";
  case JointKind::fixed:
    return "fixed joint";
  case JointKind::distance:
    return "distance joint";
  }
  return "";
}

Surface::Surface(i32 cells, f32 cell_width, f32 amplitude) : samples_per_side(cells + 1), cell_size(cell_width)
{
  const f32 half_cells = f32(cells) * 0.5f;
  for (i32 row = 0; row < samples_per_side; row++) {
    for (i32 column = 0; column < samples_per_side; column++) {
      const f32 height = amplitude * std::sin(f32(column) * 0.35f) * std::cos(f32(row) * 0.3f);
      heights.push_back(height);
      vertices.push_back({(f32(column) - half_cells) * cell_size, height, (f32(row) - half_cells) * cell_size});
    }
  }
  for (i32 row = 0; row < cells; row++) {
    for (i32 column = 0; column < cells; column++) {
      const u32 near_left = u32(row * samples_per_side + column);
      const u32 near_right = near_left + 1;
      const u32 far_left = near_left + u32(samples_per_side);
      const u32 far_right = far_left + 1;
      indices.insert(indices.end(), {near_left, far_left, near_right, near_right, far_left, far_right});
    }
  }
}

std::vector<Vec3> sphere_points(i32 count, f32 radius)
{
  // A Fibonacci spiral.
  std::vector<Vec3> points;
  for (i32 i = 0; i < count; i++) {
    const f32 y = 1 - 2 * (f32(i) + 0.5f) / f32(count);
    const f32 ring_radius = std::sqrt(1 - y * y);
    const f32 angle = 2.399963f * f32(i);
    points.push_back(Vec3{ring_radius * std::cos(angle), y, ring_radius * std::sin(angle)} * radius);
  }
  return points;
}

} // namespace benchmarks
