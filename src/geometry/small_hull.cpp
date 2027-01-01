#include "geometry/small_hull.hpp"
#include <algorithm>

namespace tumble {
namespace {

// Bits 0, 1 and 2 of a box vertex are set when x, y and z are positive.
constexpr u8 box_face_vertices[24] = {0, 4, 6, 2, 1, 3, 7, 5, 0, 1, 5, 4, 2, 6, 7, 3, 0, 2, 3, 1, 4, 5, 7, 6};
constexpr u16 box_face_start[7] = {0, 4, 8, 12, 16, 20, 24};
constexpr Vec3 box_normals[6] = {{-1, 0, 0}, {1, 0, 0}, {0, -1, 0}, {0, 1, 0}, {0, 0, -1}, {0, 0, 1}};

struct BoxEdges {
  u8 vertices[12][2];
  u8 faces[12][2];
};

constexpr u8 box_corner(i32 face, i32 corner)
{
  return box_face_vertices[face * 4 + corner % 4];
}

constexpr i32 find_box_face(u8 from, u8 to)
{
  for (i32 face = 0; face < 6; face++) {
    for (i32 k = 0; k < 4; k++) {
      if (box_corner(face, k) == from && box_corner(face, k + 1) == to) {
        return face;
      }
    }
  }
  return -1;
}

constexpr BoxEdges find_box_edges()
{
  BoxEdges edges{};
  i32 count = 0;
  for (i32 face = 0; face < 6; face++) {
    for (i32 k = 0; k < 4; k++) {
      const u8 from = box_corner(face, k);
      const u8 to = box_corner(face, k + 1);
      // Every edge is met twice, once from each face.
      if (from > to) {
        continue;
      }

      edges.vertices[count][0] = from;
      edges.vertices[count][1] = to;
      edges.faces[count][0] = u8(face);
      edges.faces[count][1] = u8(find_box_face(to, from));
      count++;
    }
  }
  return edges;
}

constexpr BoxEdges box_edges = find_box_edges();

constexpr u8 triangle_face_vertices[6] = {0, 1, 2, 0, 2, 1};
constexpr u16 triangle_face_start[3] = {0, 3, 6};
constexpr u8 triangle_edges[3][2] = {{0, 1}, {1, 2}, {2, 0}};

} // namespace

void SmallHull::connect_view(i32 vertex_count, i32 face_count, i32 edge_count)
{
  view_.vertex_count = vertex_count;
  view_.face_count = face_count;
  view_.edge_count = edge_count;
  for (i32 i = 0; i < 3; i++) {
    view_.vertices[i] = vertices_[i];
  }
  for (i32 i = 0; i < 4; i++) {
    view_.planes[i] = planes_[i];
  }
  for (i32 i = 0; i < edge_columns; i++) {
    view_.edges[i] = edges_[i];
  }
}

void SmallHull::set_box(Vec3 half_extents)
{
  for (i32 i = 0; i < 8; i++) {
    for (i32 axis = 0; axis < 3; axis++) {
      vertices_[axis][i] = i >> axis & 1 ? half_extents[axis] : -half_extents[axis];
    }
  }

  // The lanes after the last face and edge repeat the first one.
  for (i32 i = 0; i < 8; i++) {
    const i32 face = i < 6 ? i : 0;
    for (i32 axis = 0; axis < 3; axis++) {
      planes_[axis][i] = box_normals[face][axis];
    }
    planes_[3][i] = half_extents[face / 2];
  }
  for (i32 i = 0; i < 16; i++) {
    const i32 edge = i < 12 ? i : 0;
    const i32 from = box_edges.vertices[edge][0];
    const i32 to = box_edges.vertices[edge][1];
    for (i32 axis = 0; axis < 3; axis++) {
      edges_[edge_point + axis][i] = vertices_[axis][from];
      edges_[edge_direction + axis][i] = vertices_[axis][from] - vertices_[axis][to];
      edges_[edge_first_normal + axis][i] = box_normals[box_edges.faces[edge][0]][axis];
      edges_[edge_second_normal + axis][i] = box_normals[box_edges.faces[edge][1]][axis];
    }
  }

  connect_view(8, 6, 12);
  view_.edge_vertices = box_edges.vertices;
  view_.face_start = box_face_start;
  view_.face_vertices = box_face_vertices;
  view_.center = {};
  view_.inner_radius = std::min(half_extents.x, std::min(half_extents.y, half_extents.z));
}

void SmallHull::set_triangle(const Vec3 corners[3], Vec3 normal)
{
  // Face 0 is the front and face 1 the back. Unused lanes repeat the first vertex, face and edge.
  const f32 offset = dot(normal, corners[0]);
  for (i32 i = 0; i < 8; i++) {
    const Vec3 corner = corners[i < 3 ? i : 0];
    const Vec3 face_normal = i == 1 ? -normal : normal;
    for (i32 axis = 0; axis < 3; axis++) {
      vertices_[axis][i] = corner[axis];
      planes_[axis][i] = face_normal[axis];
    }
    planes_[3][i] = i == 1 ? -offset : offset;
  }

  for (i32 edge = 0; edge < 3; edge++) {
    const Vec3 from = corners[edge];
    const Vec3 direction = from - corners[edge == 2 ? 0 : edge + 1];
    for (i32 axis = 0; axis < 3; axis++) {
      edges_[edge_point + axis][edge] = from[axis];
      edges_[edge_direction + axis][edge] = direction[axis];
    }
  }
  for (i32 axis = 0; axis < 3; axis++) {
    Float8(normal[axis]).store(edges_[edge_first_normal + axis]);
    Float8(-normal[axis]).store(edges_[edge_second_normal + axis]);
    for (i32 i = 3; i < 8; i++) {
      edges_[edge_point + axis][i] = edges_[edge_point + axis][0];
      edges_[edge_direction + axis][i] = edges_[edge_direction + axis][0];
    }
  }

  connect_view(3, 2, 3);
  view_.edge_vertices = triangle_edges;
  view_.face_start = triangle_face_start;
  view_.face_vertices = triangle_face_vertices;
  view_.center = (corners[0] + corners[1] + corners[2]) * (1.0f / 3);
  view_.inner_radius = 0;
}

} // namespace tumble
