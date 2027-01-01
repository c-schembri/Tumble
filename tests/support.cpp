#include "support.hpp"

namespace support {

Vec3 Random::direction()
{
  while (true) {
    const Vec3 v{between(-1, 1), between(-1, 1), between(-1, 1)};
    const f32 size = length(v);
    if (size > 0.1f && size < 1) {
      return v / size;
    }
  }
}

Quat Random::rotation()
{
  const Vec3 axis = direction();
  return Quat::axis_angle(axis, between(-3, 3));
}

Array<Vec3> box_corners(Vec3 half_extents)
{
  Array<Vec3> corners;
  for (const f32 x : {-half_extents.x, half_extents.x}) {
    for (const f32 y : {-half_extents.y, half_extents.y}) {
      for (const f32 z : {-half_extents.z, half_extents.z}) {
        corners.push_back({x, y, z});
      }
    }
  }
  return corners;
}

Shape box_hull(Vec3 half_extents)
{
  return valid(Shape::hull(box_corners(half_extents)));
}

Shape valid(Result<Shape> shape)
{
  tumble::detail::require(shape.has_value(), "a test needs a valid shape");
  return *shape;
}

// Adds both triangles of a cell given its corners.
static void add_cell(Array<u32> &indices, u32 near_left, u32 far_left, u32 near_right, u32 far_right)
{
  for (const u32 index : {near_left, far_left, near_right, near_right, far_left, far_right}) {
    indices.push_back(index);
  }
}

Shape torus(i32 rings, i32 segments, f32 major_radius, f32 minor_radius)
{
  const auto vertex_at = [&](i32 ring, i32 segment) {
    return u32(ring % rings * segments + segment % segments);
  };
  Array<Vec3> vertices;
  Array<u32> indices;
  for (i32 ring = 0; ring < rings; ring++) {
    for (i32 segment = 0; segment < segments; segment++) {
      const f32 around = 2 * pi * f32(ring) / f32(rings);
      const f32 across = 2 * pi * f32(segment) / f32(segments);
      const f32 distance_to_axis = major_radius + minor_radius * std::cos(across);
      vertices.push_back(
        {distance_to_axis * std::cos(around), minor_radius * std::sin(across), distance_to_axis * std::sin(around)});
      add_cell(
        indices,
        vertex_at(ring, segment),
        vertex_at(ring, segment + 1),
        vertex_at(ring + 1, segment),
        vertex_at(ring + 1, segment + 1));
    }
  }
  return valid(Shape::mesh(vertices, indices));
}

Shape grid_mesh(i32 cells, f32 size, f32 (*height)(f32 x, f32 z))
{
  Array<Vec3> vertices;
  for (i32 row = 0; row <= cells; row++) {
    for (i32 column = 0; column <= cells; column++) {
      const f32 x = (f32(column) / f32(cells) - 0.5f) * size;
      const f32 z = (f32(row) / f32(cells) - 0.5f) * size;
      vertices.push_back({x, height(x, z), z});
    }
  }

  const auto vertex_at = [&](i32 column, i32 row) {
    return u32(row * (cells + 1) + column);
  };
  Array<u32> indices;
  for (i32 row = 0; row < cells; row++) {
    for (i32 column = 0; column < cells; column++) {
      add_cell(
        indices,
        vertex_at(column, row),
        vertex_at(column, row + 1),
        vertex_at(column + 1, row),
        vertex_at(column + 1, row + 1));
    }
  }
  return valid(Shape::mesh(vertices, indices));
}

Shape flat_mesh(i32 cells, f32 size)
{
  return grid_mesh(cells, size, [](f32, f32) {
    return 0.0f;
  });
}

Body add_ground(World &world, const Material &material)
{
  return world.create_static({.position = {0, -1, 0}, .shape = Shape::box({100, 1, 100}), .material = material});
}

void simulate(World &world, f32 seconds)
{
  const i32 steps = i32(seconds / time_step + 0.5f);
  for (i32 i = 0; i < steps; i++) {
    world.step(time_step);
  }
}

Vec3 up_axis(const Body &body)
{
  return rotate(body.rotation(), {0, 1, 0});
}

} // namespace support
