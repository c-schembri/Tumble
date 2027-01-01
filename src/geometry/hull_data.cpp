#include "geometry/hull.hpp"
#include "geometry/volume_integrals.hpp"
#include <algorithm>

namespace tumble::detail {
namespace {

// Finds the face to the left of each directed edge.
class DirectedEdges {
public:
  explicit DirectedEdges(const HullData &hull) : first_(std::size_t(hull.vertex_count), -1)
  {
    edges_.reserve(hull.face_vertices.size());
    for (i32 face = 0; face < hull.face_count; face++) {
      const i32 start = hull.face_start[face];
      const i32 count = hull.face_start[face + 1] - start;
      for (i32 k = 0; k < count; k++) {
        i32 &first = first_[hull.face_vertices[start + k]];
        edges_.push_back({hull.face_vertices[start + (k + 1) % count], face, first});
        first = i32(edges_.size()) - 1;
      }
    }
  }

  // Returns -1 when no face has this edge.
  i32 face_of(i32 from, i32 to) const
  {
    for (i32 i = first_[from]; i >= 0; i = edges_[i].next) {
      if (edges_[i].to == to) {
        return edges_[i].face;
      }
    }
    return -1;
  }

private:
  // The edges that leave a vertex form a list.
  struct Edge {
    i32 to;
    i32 face;
    i32 next;
  };

  Array<Edge> edges_;
  Array<i32> first_;
};

// Extends an array to a multiple of 8 with copies of its first element.
void pad(Array<f32> &values, i32 count)
{
  values.resize(std::size_t(pad8(count)), values[0]);
}

} // namespace

bool HullData::finish()
{
  for (Array<f32> &coordinates : vertices) {
    coordinates.resize(std::size_t(vertex_count));
  }
  face_count = i32(face_start.size()) - 1;
  box = {};
  for (i32 i = 0; i < vertex_count; i++) {
    box.add(vertex(i));
  }

  if (!compute_planes_and_mass() || !compute_edges()) {
    return false;
  }

  for (Array<f32> &coordinates : vertices) {
    pad(coordinates, vertex_count);
  }
  for (Array<f32> &column : planes) {
    pad(column, face_count);
  }
  for (Array<f32> &column : edges) {
    pad(column, edge_count);
  }
  return true;
}

bool HullData::compute_planes_and_mass()
{
  const Vec3 origin = box.center();
  VolumeIntegrals integrals;
  for (Array<f32> &column : planes) {
    column.assign(std::size_t(face_count), 0);
  }

  for (i32 face = 0; face < face_count; face++) {
    const i32 start = face_start[face];
    const i32 count = face_start[face + 1] - start;
    const auto corner = [&](i32 k) {
      return Double3(vertex(face_vertices[start + k]) - origin);
    };

    Double3 normal;
    for (i32 k = 1; k + 1 < count; k++) {
      const Double3 a = corner(0);
      const Double3 b = corner(k);
      const Double3 c = corner(k + 1);
      normal = normal + cross(b - a, c - a);
      integrals.add(dot(a, cross(b, c)), a + b + c, a, b, c);
    }

    const f64 normal_length = std::sqrt(dot(normal, normal));
    if (!(normal_length > 0)) {
      return false;
    }

    const Vec3 unit_normal{f32(normal.x / normal_length), f32(normal.y / normal_length), f32(normal.z / normal_length)};
    f32 offset = -FLT_MAX;
    for (i32 k = 0; k < count; k++) {
      offset = std::max(offset, dot(unit_normal, vertex(face_vertices[start + k])));
    }
    planes[0][face] = unit_normal.x;
    planes[1][face] = unit_normal.y;
    planes[2][face] = unit_normal.z;
    planes[3][face] = offset;
  }

  if (!(integrals.volume > 0)) {
    return false;
  }
  unit_mass = integrals.mass_properties(origin);

  inner_radius = FLT_MAX;
  for (i32 face = 0; face < face_count; face++) {
    const Vec3 normal{planes[0][face], planes[1][face], planes[2][face]};
    inner_radius = std::min(inner_radius, planes[3][face] - dot(normal, unit_mass.center));
  }
  inner_radius = std::max(inner_radius, 0.0f);
  return true;
}

bool HullData::compute_edges()
{
  const DirectedEdges directed(*this);
  for (Array<f32> &column : edges) {
    column.clear();
  }
  edge_vertices.clear();

  for (i32 face = 0; face < face_count; face++) {
    const i32 start = face_start[face];
    const i32 count = face_start[face + 1] - start;
    for (i32 k = 0; k < count; k++) {
      const i32 from = face_vertices[start + k];
      const i32 to = face_vertices[start + (k + 1) % count];
      const i32 other_face = directed.face_of(to, from);
      if (other_face < 0) {
        return false;
      }
      // Every edge is met twice, once from each face.
      if (from > to) {
        continue;
      }

      const Vec3 point = vertex(from);
      const Vec3 direction = point - vertex(to);
      for (i32 axis = 0; axis < 3; axis++) {
        edges[edge_point + axis].push_back(point[axis]);
        edges[edge_direction + axis].push_back(direction[axis]);
        edges[edge_first_normal + axis].push_back(planes[axis][face]);
        edges[edge_second_normal + axis].push_back(planes[axis][other_face]);
      }
      edge_vertices.push_back(u8(from));
      edge_vertices.push_back(u8(to));
    }
  }
  edge_count = i32(edges[0].size());
  return true;
}

HullView HullData::view() const
{
  HullView result;
  result.vertex_count = vertex_count;
  result.face_count = face_count;
  result.edge_count = edge_count;
  for (i32 i = 0; i < 3; i++) {
    result.vertices[i] = vertices[i].data();
  }
  for (i32 i = 0; i < 4; i++) {
    result.planes[i] = planes[i].data();
  }
  for (i32 i = 0; i < edge_columns; i++) {
    result.edges[i] = edges[i].data();
  }
  result.edge_vertices = reinterpret_cast<const u8(*)[2]>(edge_vertices.data());
  result.face_start = face_start.data();
  result.face_vertices = face_vertices.data();
  result.center = unit_mass.center;
  result.inner_radius = inner_radius;
  return result;
}

} // namespace tumble::detail
