#include "geometry/surface.hpp"

namespace tumble {
namespace {

// Finds triangles by their directed edges. The edges are bucketed by the vertex they leave.
class EdgeTable {
public:
  explicit EdgeTable(const detail::MeshData &mesh);

  struct Match {
    i32 count = 0;
    // The last edge found, as triangle * 3 + edge.
    i32 corner = 0;
  };

  Match find(u32 from, u32 to) const
  {
    Match match;
    for (i32 i = start_[from], end = start_[from + 1]; i < end; i++) {
      // Whether an edge matches is not predictable, so there is no branch.
      const bool found = edges_[i].to == to;
      match.corner = found ? edges_[i].corner : match.corner;
      match.count += found;
    }
    return match;
  }

private:
  struct Edge {
    u32 to;
    i32 corner;
  };

  Array<i32> start_;
  Array<Edge> edges_;
};

i32 next_corner(i32 corner)
{
  return corner % 3 == 2 ? corner - 2 : corner + 1;
}

// Whether an edge is convex and sharper than the smoothing threshold.
bool is_sharp_edge(Vec3 normal, Vec3 point_on_edge, Vec3 other_normal, Vec3 other_apex, f32 cos_smooth)
{
  const bool is_convex = dot(normal, other_apex - point_on_edge) < 0;
  const bool is_sharp = dot(normal, other_normal) < cos_smooth;
  return is_convex && is_sharp;
}

EdgeTable::EdgeTable(const detail::MeshData &mesh) : start_(mesh.vertices.size() + 1, 0), edges_(mesh.indices.size())
{
  for (const u32 vertex : mesh.indices) {
    start_[vertex]++;
  }

  // start_ holds the end of each bucket until the loop below has filled the buckets from the back.
  i32 sum = 0;
  for (i32 &start : start_) {
    sum += start;
    start = sum;
  }
  for (i32 corner = i32(mesh.indices.size()) - 1; corner >= 0; corner--) {
    const i32 slot = --start_[mesh.indices[corner]];
    edges_[slot] = {mesh.indices[next_corner(corner)], corner};
  }
}

} // namespace

Array<EdgeFlags> detail::MeshData::classify_edges() const
{
  const i32 count = triangle_count();
  Array<Vec3> normals(static_cast<std::size_t>(count));
  for (i32 i = 0; i < count; i++) {
    Vec3 corners[3];
    triangle(i, corners);
    normals[i] = normalize(cross(corners[1] - corners[0], corners[2] - corners[0]));
  }

  const EdgeTable table(*this);
  const f32 cos_smooth = detail::sine_cosine(options.smooth_edge_angle).cosine;
  Array<EdgeFlags> flags(std::size_t(count), 0);
  for (i32 corner = 0; corner < count * 3; corner++) {
    const u32 from = indices[corner];
    const u32 to = indices[next_corner(corner)];
    const EdgeTable::Match opposite = table.find(to, from);
    const EdgeTable::Match same = table.find(from, to);

    // Open and non-manifold edges are always active.
    bool is_active = true;
    if (opposite.count == 1 && same.count == 1) {
      const i32 apex = next_corner(next_corner(opposite.corner));
      is_active = is_sharp_edge(
        normals[corner / 3],
        vertices[from],
        normals[opposite.corner / 3],
        vertices[indices[apex]],
        cos_smooth);
    }
    flags[corner / 3] |= EdgeFlags(i32(is_active) << corner % 3);
  }
  return flags;
}

void detail::MeshData::build()
{
  cos_smooth_edge = detail::sine_cosine(options.smooth_edge_angle * 1.1f).cosine;
  box = {};
  for (i32 i = 0; i < triangle_count(); i++) {
    Vec3 corners[3];
    triangle(i, corners);
    box.add(triangle_bounds(corners));
  }

  const Array<EdgeFlags> flags = classify_edges();
  const Array<i32> order = build_mesh_hierarchy(*this);

  // Store the triangles in the order of the hierarchy.
  Array<u32> sorted_indices(indices.size());
  Array<u32> sorted_original(order.size());
  active_edges.resize(order.size());
  for (std::size_t i = 0; i < order.size(); i++) {
    const std::size_t source = std::size_t(order[i]);
    for (std::size_t k = 0; k < 3; k++) {
      sorted_indices[i * 3 + k] = indices[source * 3 + k];
    }
    sorted_original[i] = original_triangle[source];
    active_edges[i] = flags[source];
  }
  indices = std::move(sorted_indices);
  original_triangle = std::move(sorted_original);
}

} // namespace tumble
