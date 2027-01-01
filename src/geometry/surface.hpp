#pragma once

#include <tumble/shape.hpp>
#include "core/simd.hpp"
#include "geometry/primitives.hpp"
#include <algorithm>
#include <bit>
#include <climits>

namespace tumble {

/// Bit i is set when edge i, from vertex i to i + 1, may produce its own contact normal.
using EdgeFlags = u8;

/// A node with eight children of a bounding volume hierarchy over triangles.
struct WideNode {
  static constexpr i32 no_child = INT_MAX;

  f32 lo[3][8];
  f32 hi[3][8];
  // The index of a node, ~(first triangle) for leaves, or no_child.
  i32 child[8];
  // Triangles in a leaf.
  u8 count[8];
};

struct detail::MeshData {
  Array<Vec3> vertices;
  // In the order of the hierarchy.
  Array<u32> indices;
  // Where each triangle was in the user's input.
  Array<u32> original_triangle;
  Array<EdgeFlags> active_edges;
  Array<WideNode> nodes;
  Aabb box;
  MeshOptions options;
  // Of a slightly larger angle than options.smooth_edge_angle. Contacts on smooth edges may lean over this far.
  f32 cos_smooth_edge = 1;

  i32 triangle_count() const
  {
    return i32(indices.size() / 3);
  }

  void triangle(i32 index, Vec3 corners[3]) const
  {
    const u32 *const triangle_indices = &indices[std::size_t(index) * 3];
    for (i32 k = 0; k < 3; k++) {
      corners[k] = vertices[triangle_indices[k]];
    }
  }

  /// Computes everything else from the vertices, indices and options.
  void build();

private:
  Array<EdgeFlags> classify_edges() const;
};

struct detail::HeightFieldData {
  i32 columns = 0;
  i32 rows = 0;
  // Scaled.
  Array<f32> heights;
  // Two triangles per cell.
  Array<EdgeFlags> active_edges;
  f32 cell_x = 1;
  f32 cell_z = 1;
  f32 origin_x = 0;
  f32 origin_z = 0;
  Aabb box;
  RaycastSide raycast_side = RaycastSide::front;
  f32 smooth_edge_angle = 0;
  // See MeshData.
  f32 cos_smooth_edge = 1;

  i32 cell_columns() const
  {
    return columns - 1;
  }

  i32 cell_rows() const
  {
    return rows - 1;
  }

  const f32 *row_heights(i32 row) const
  {
    return &heights[std::size_t(row) * std::size_t(columns)];
  }

  Vec3 point(i32 column, i32 row) const
  {
    return {origin_x + cell_x * f32(column), row_heights(row)[column], origin_z + cell_z * f32(row)};
  }

  i32 triangle_count() const
  {
    return cell_columns() * cell_rows() * 2;
  }

  /// `half` is 0 or 1.
  i32 triangle_index(i32 column, i32 row, i32 half) const
  {
    return (row * cell_columns() + column) * 2 + half;
  }

  void triangle(i32 index, Vec3 corners[3]) const;

  /// Computes the edge flags from the heights.
  void classify_edges();
};

/// Calls visit(triangle index, corners, edge flags) for the triangles whose bounds touch `box`, which is in the space
/// of the shape, until it returns false. Returns whether all of them were visited.
template <class Visit>
bool for_each_triangle(const detail::MeshData &mesh, const Aabb &box, Visit &&visit)
{
  if (mesh.nodes.empty()) {
    return true;
  }

  const Vec3x8 box_lo(box.lo);
  const Vec3x8 box_hi(box.hi);
  i32 stack[256];
  i32 stack_size = 0;
  stack[stack_size++] = 0;
  while (stack_size > 0) {
    const WideNode &node = mesh.nodes[stack[--stack_size]];
    const Float8 below = (Float8::load(node.lo[0]) <= box_hi.x) & (Float8::load(node.lo[1]) <= box_hi.y) &
      (Float8::load(node.lo[2]) <= box_hi.z);
    const Float8 above = (Float8::load(node.hi[0]) >= box_lo.x) & (Float8::load(node.hi[1]) >= box_lo.y) &
      (Float8::load(node.hi[2]) >= box_lo.z);

    for (u32 lanes = u32(move_mask(below & above)); lanes != 0; lanes &= lanes - 1) {
      const i32 lane = std::countr_zero(lanes);
      const i32 child = node.child[lane];
      if (child == WideNode::no_child) {
        continue;
      }
      if (child >= 0) {
        stack[stack_size++] = child;
        continue;
      }

      const i32 first = ~child;
      for (i32 triangle = first; triangle < first + node.count[lane]; triangle++) {
        Vec3 corners[3];
        mesh.triangle(triangle, corners);
        if (!triangle_bounds(corners).overlaps(box)) {
          continue;
        }
        if (!visit(triangle, corners, mesh.active_edges[triangle])) {
          return false;
        }
      }
    }
  }
  return true;
}

template <class Visit>
bool for_each_triangle(const detail::HeightFieldData &field, const Aabb &box, Visit &&visit)
{
  if (!box.overlaps(field.box)) {
    return true;
  }

  const auto cell_at = [](f32 position, i32 cell_count) {
    return i32(std::clamp(std::floor(position), 0.0f, f32(cell_count - 1)));
  };
  const i32 first_column = cell_at((box.lo.x - field.origin_x) / field.cell_x, field.cell_columns());
  const i32 last_column = cell_at((box.hi.x - field.origin_x) / field.cell_x, field.cell_columns());
  const i32 first_row = cell_at((box.lo.z - field.origin_z) / field.cell_z, field.cell_rows());
  const i32 last_row = cell_at((box.hi.z - field.origin_z) / field.cell_z, field.cell_rows());

  for (i32 row = first_row; row <= last_row; row++) {
    const f32 *const near = field.row_heights(row);
    const f32 *const far = near + field.columns;
    for (i32 column = first_column; column <= last_column; column++) {
      const i32 next = column + 1;
      const f32 lowest = std::min(std::min(near[column], near[next]), std::min(far[column], far[next]));
      const f32 highest = std::max(std::max(near[column], near[next]), std::max(far[column], far[next]));
      if (lowest > box.hi.y || highest < box.lo.y) {
        continue;
      }

      for (i32 half = 0; half < 2; half++) {
        const i32 triangle = field.triangle_index(column, row, half);
        Vec3 corners[3];
        field.triangle(triangle, corners);
        if (!triangle_bounds(corners).overlaps(box)) {
          continue;
        }
        if (!visit(triangle, corners, field.active_edges[triangle])) {
          return false;
        }
      }
    }
  }
  return true;
}

/// `surface` is a mesh or a height field.
template <class Visit>
bool for_each_triangle(const Shape &surface, const Aabb &box, Visit &&visit)
{
  if (surface.type() == ShapeType::mesh) {
    return for_each_triangle(*surface.mesh_data(), box, visit);
  }
  return for_each_triangle(*surface.height_field_data(), box, visit);
}

/// See MeshData. `surface` is a mesh or a height field.
inline f32 cos_smooth_edge(const Shape &surface)
{
  if (surface.type() == ShapeType::mesh) {
    return surface.mesh_data()->cos_smooth_edge;
  }
  return surface.height_field_data()->cos_smooth_edge;
}

/// `mesh.vertices` and `mesh.indices` must be set. Fills `mesh.nodes` and returns the order of the triangles in the
/// leaves.
Array<i32> build_mesh_hierarchy(detail::MeshData &mesh);

Result<std::shared_ptr<detail::HeightFieldData>> build_height_field(const HeightFieldOptions &options);

} // namespace tumble
