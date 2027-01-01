#pragma once

#include <tumble/shape.hpp>
#include "core/simd.hpp"

namespace tumble {

// The first of the three columns that hold each vector of an edge.
constexpr i32 edge_point = 0;
// From the second to the first vertex, parallel to first normal x second normal.
constexpr i32 edge_direction = 3;
// Normals of the two adjacent faces.
constexpr i32 edge_first_normal = 6;
constexpr i32 edge_second_normal = 9;
constexpr i32 edge_columns = 12;

/// A borrowed convex polyhedron, stored as one array per coordinate. All float arrays are padded to a multiple of 8
/// with repeated elements.
struct HullView {
  i32 vertex_count = 0;
  i32 face_count = 0;
  i32 edge_count = 0;
  const f32 *vertices[3] = {};
  // Normal and offset of each face. dot(normal, x) <= offset holds inside.
  const f32 *planes[4] = {};
  const f32 *edges[edge_columns] = {};
  const u8 (*edge_vertices)[2] = nullptr;
  // face_count + 1 entries into face_vertices.
  const u16 *face_start = nullptr;
  // Counter-clockwise loops.
  const u8 *face_vertices = nullptr;
  Vec3 center{};
  // Radius of a ball around `center` that fits inside.
  f32 inner_radius = 0;

  Vec3 vertex(i32 index) const
  {
    return {vertices[0][index], vertices[1][index], vertices[2][index]};
  }

  Vec3 normal(i32 face) const
  {
    return {planes[0][face], planes[1][face], planes[2][face]};
  }

  f32 offset(i32 face) const
  {
    return planes[3][face];
  }

  Vec3 edge_vector(i32 first_column, i32 edge) const
  {
    return {edges[first_column][edge], edges[first_column + 1][edge], edges[first_column + 2][edge]};
  }

  /// Loads eight vectors of edges [first_edge, first_edge + 8).
  TUMBLE_INLINE Vec3x8 edge_vectors(i32 first_column, i32 first_edge) const
  {
    return {
      Float8::load(edges[first_column] + first_edge),
      Float8::load(edges[first_column + 1] + first_edge),
      Float8::load(edges[first_column + 2] + first_edge)};
  }

  TUMBLE_INLINE Vec3x8 vertices_at(i32 first) const
  {
    return {Float8::load(vertices[0] + first), Float8::load(vertices[1] + first), Float8::load(vertices[2] + first)};
  }

  TUMBLE_INLINE Vec3x8 normals_at(i32 first) const
  {
    return {Float8::load(planes[0] + first), Float8::load(planes[1] + first), Float8::load(planes[2] + first)};
  }

  TUMBLE_INLINE Float8 offsets_at(i32 first) const
  {
    return Float8::load(planes[3] + first);
  }
};

/// The geometry of a hull shape. See HullView for the layout.
struct detail::HullData {
  i32 vertex_count = 0;
  i32 face_count = 0;
  i32 edge_count = 0;
  Array<f32> vertices[3];
  Array<f32> planes[4];
  Array<f32> edges[edge_columns];
  // Pairs.
  Array<u8> edge_vertices;
  Array<u16> face_start;
  Array<u8> face_vertices;
  Aabb box;
  // For density 1.
  MassProperties unit_mass;
  f32 inner_radius = 0;

  HullView view() const;

  Vec3 vertex(i32 index) const
  {
    return {vertices[0][index], vertices[1][index], vertices[2][index]};
  }

  /// Computes everything else from the vertices and the face loops. Returns false when the faces don't enclose a
  /// volume.
  [[nodiscard]] bool finish();

private:
  bool compute_planes_and_mass();
  bool compute_edges();
};

Result<std::shared_ptr<detail::HullData>> build_hull(std::span<const Vec3> points);

} // namespace tumble
