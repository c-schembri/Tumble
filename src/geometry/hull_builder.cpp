#include "geometry/double3.hpp"
#include "geometry/hull.hpp"
#include <algorithm>

namespace tumble {
namespace {

struct Triangle {
  i32 vertices[3];
  // The triangle across the edge from vertex i to vertex i + 1.
  i32 neighbours[3];
  Double3 normal;
  f64 offset = 0;
  // Points in front of this triangle that belong to no other.
  Array<i32> outside;
  i32 farthest = -1;
  f64 farthest_height = 0;
  bool alive = true;
  // The polygon it was merged into.
  i32 group = -1;
};

using Loop = Array<i32>;

// Quickhull in double precision. Grows a tetrahedron by the farthest point until no point is outside or the vertex
// limit is reached, then merges coplanar triangles into polygons.
class HullBuilder {
public:
  explicit HullBuilder(std::span<const Vec3> input);

  // Returns false when the points are too few or lie in a plane.
  bool grow();

  // Returns null when rounding left a surface that is not closed.
  std::shared_ptr<detail::HullData> extract();

private:
  struct Edge {
    i32 from;
    i32 to;
    i32 outer_triangle;
  };

  template <class Value>
  i32 farthest_point(const Array<i32> &candidates, Value &&value_of, f64 &best_value) const;

  bool create_tetrahedron();
  i32 add_triangle(i32 a, i32 b, i32 c, i32 neighbour_ab, i32 neighbour_bc, i32 neighbour_ca);
  void assign_outside(i32 point, std::size_t first_triangle);
  void update_farthest(Triangle &triangle);
  i32 triangle_with_farthest_point() const;

  bool add_point(i32 seed, i32 point);
  void find_horizon(i32 seed, i32 point);
  bool order_horizon();
  void fill_horizon(i32 point);

  Array<i32> triangles_by_area() const;
  Array<i32> merge_coplanar(i32 seed, i32 group);
  void add_loops(const Array<i32> &members, i32 group, Array<Loop> &loops) const;

  f64 height(const Triangle &triangle, i32 point) const
  {
    return dot(triangle.normal, points_[point]) - triangle.offset;
  }

  Array<Double3> points_;
  Array<Triangle> triangles_;
  Aabb box_;
  Double3 centroid_;
  f64 extent_ = 0;
  // Distances below this count as zero.
  f64 tolerance_ = 0;

  // Scratch memory of add_point().
  Array<i32> visible_;
  Array<Edge> horizon_;
  Array<Edge> ordered_horizon_;
};

HullBuilder::HullBuilder(std::span<const Vec3> input)
{
  for (const Vec3 point : input) {
    box_.add(point);
  }
  const Vec3 center = box_.center();
  const Vec3 size = box_.hi - box_.lo;
  extent_ = std::max(size.x, std::max(size.y, size.z));
  tolerance_ = 1e-5 * extent_;

  points_.reserve(input.size());
  for (const Vec3 point : input) {
    points_.push_back(Double3(point) - Double3(center));
  }
  for (const Double3 point : points_) {
    centroid_ = centroid_ + point * (1.0 / f64(points_.size()));
  }
}

// Near ties go to the point farthest from the centroid, which is always a true hull vertex. Points inside the edges and
// faces of regular grids are therefore never picked.
template <class Value>
i32 HullBuilder::farthest_point(const Array<i32> &candidates, Value &&value_of, f64 &best_value) const
{
  best_value = -1e300;
  for (const i32 candidate : candidates) {
    best_value = std::max(best_value, value_of(points_[candidate]));
  }

  i32 best = -1;
  f64 best_spread = -1;
  for (const i32 candidate : candidates) {
    const Double3 point = points_[candidate];
    if (value_of(point) < best_value - tolerance_ * 0.1) {
      continue;
    }

    const f64 spread = dot(point - centroid_, point - centroid_);
    if (spread > best_spread) {
      best_spread = spread;
      best = candidate;
    }
  }
  return best;
}

bool HullBuilder::create_tetrahedron()
{
  Array<i32> all(points_.size());
  for (std::size_t i = 0; i < all.size(); i++) {
    all[i] = i32(i);
  }

  const f64 smallest_size = tolerance_ * 10;
  const auto length_of = [](Double3 v) {
    return std::sqrt(dot(v, v));
  };

  f64 distance;
  const auto from_centroid = [&](Double3 point) {
    return length_of(point - centroid_);
  };
  const i32 a = farthest_point(all, from_centroid, distance);

  const auto from_a = [&](Double3 point) {
    return length_of(point - points_[a]);
  };
  const i32 b = farthest_point(all, from_a, distance);
  if (distance < smallest_size) {
    return false;
  }

  const Double3 line = (points_[b] - points_[a]) * (1 / distance);
  const auto from_line = [&](Double3 point) {
    return length_of(cross(line, point - points_[a]));
  };
  const i32 c = farthest_point(all, from_line, distance);
  if (distance < smallest_size) {
    return false;
  }

  Double3 normal = cross(line, points_[c] - points_[a]);
  normal = normal * (1 / length_of(normal));
  const auto from_plane = [&](Double3 point) {
    return std::fabs(dot(normal, point - points_[a]));
  };
  const i32 d = farthest_point(all, from_plane, distance);
  if (distance < smallest_size) {
    return false;
  }

  // Order the base so that d is behind it.
  i32 v[4] = {a, b, c, d};
  if (dot(normal, points_[d] - points_[a]) > 0) {
    std::swap(v[1], v[2]);
  }
  add_triangle(v[0], v[1], v[2], 3, 2, 1);
  add_triangle(v[0], v[2], v[3], 0, 2, 3);
  add_triangle(v[2], v[1], v[3], 0, 3, 1);
  add_triangle(v[1], v[0], v[3], 0, 1, 2);

  for (const i32 point : all) {
    const bool is_corner = point == a || point == b || point == c || point == d;
    if (!is_corner) {
      assign_outside(point, 0);
    }
  }
  for (Triangle &triangle : triangles_) {
    update_farthest(triangle);
  }
  return true;
}

i32 HullBuilder::add_triangle(i32 a, i32 b, i32 c, i32 neighbour_ab, i32 neighbour_bc, i32 neighbour_ca)
{
  Triangle triangle;
  triangle.vertices[0] = a;
  triangle.vertices[1] = b;
  triangle.vertices[2] = c;
  triangle.neighbours[0] = neighbour_ab;
  triangle.neighbours[1] = neighbour_bc;
  triangle.neighbours[2] = neighbour_ca;
  const Double3 normal = cross(points_[b] - points_[a], points_[c] - points_[a]);
  triangle.normal = normal * (1 / std::max(std::sqrt(dot(normal, normal)), 1e-300));
  triangle.offset = dot(triangle.normal, points_[a]);
  triangles_.push_back(std::move(triangle));
  return i32(triangles_.size()) - 1;
}

// Gives a point to the triangle it is highest above, if it is outside at all.
void HullBuilder::assign_outside(i32 point, std::size_t first_triangle)
{
  f64 best_height = tolerance_;
  i32 best = -1;
  for (std::size_t i = first_triangle; i < triangles_.size(); i++) {
    if (!triangles_[i].alive) {
      continue;
    }

    const f64 point_height = height(triangles_[i], point);
    if (point_height > best_height) {
      best_height = point_height;
      best = i32(i);
    }
  }

  if (best >= 0) {
    triangles_[best].outside.push_back(point);
  }
}

void HullBuilder::update_farthest(Triangle &triangle)
{
  triangle.farthest = -1;
  if (triangle.outside.empty()) {
    return;
  }

  const auto height_of = [&](Double3 point) {
    return dot(triangle.normal, point) - triangle.offset;
  };
  triangle.farthest = farthest_point(triangle.outside, height_of, triangle.farthest_height);
}

i32 HullBuilder::triangle_with_farthest_point() const
{
  i32 best = -1;
  for (i32 i = 0; i < i32(triangles_.size()); i++) {
    const Triangle &triangle = triangles_[i];
    if (!triangle.alive || triangle.farthest < 0) {
      continue;
    }
    if (best < 0 || triangle.farthest_height > triangles_[best].farthest_height) {
      best = i;
    }
  }
  return best;
}

bool HullBuilder::grow()
{
  if (points_.size() < 4 || !(extent_ > 0) || !create_tetrahedron()) {
    return false;
  }

  i32 vertex_count = 4;
  while (vertex_count < Shape::max_hull_vertices) {
    const i32 triangle = triangle_with_farthest_point();
    if (triangle < 0) {
      break;
    }
    if (add_point(triangle, triangles_[triangle].farthest)) {
      vertex_count++;
    }
  }
  return true;
}

// Flood fills the triangles that see `point` and collects the edges around them.
void HullBuilder::find_horizon(i32 seed, i32 point)
{
  visible_.assign(1, seed);
  triangles_[seed].alive = false;
  horizon_.clear();
  for (std::size_t i = 0; i < visible_.size(); i++) {
    const Triangle &triangle = triangles_[visible_[i]];
    for (i32 k = 0; k < 3; k++) {
      const i32 neighbour_index = triangle.neighbours[k];
      Triangle &neighbour = triangles_[neighbour_index];
      const bool already_visible = !neighbour.alive &&
        std::find(visible_.begin(), visible_.end(), neighbour_index) != visible_.end();
      if (already_visible) {
        continue;
      }

      if (neighbour.alive && height(neighbour, point) > tolerance_ * 0.1) {
        neighbour.alive = false;
        visible_.push_back(neighbour_index);
      } else {
        horizon_.push_back({triangle.vertices[k], triangle.vertices[(k + 1) % 3], neighbour_index});
      }
    }
  }
}

// Returns false when rounding left a horizon that is not one closed loop.
bool HullBuilder::order_horizon()
{
  ordered_horizon_.assign(1, horizon_[0]);
  const i32 start = horizon_[0].from;
  while (ordered_horizon_.size() < horizon_.size()) {
    const i32 end = ordered_horizon_.back().to;
    const auto next = std::find_if(horizon_.begin(), horizon_.end(), [&](const Edge &edge) {
      return edge.from == end;
    });
    if (next == horizon_.end() || next->from == start) {
      break;
    }
    ordered_horizon_.push_back(*next);
  }
  return ordered_horizon_.size() == horizon_.size() && ordered_horizon_.back().to == start;
}

// Connects the horizon to the new vertex.
void HullBuilder::fill_horizon(i32 point)
{
  const i32 first = i32(triangles_.size());
  const i32 count = i32(ordered_horizon_.size());
  for (i32 i = 0; i < count; i++) {
    const Edge edge = ordered_horizon_[i];
    const i32 next = first + (i + 1) % count;
    const i32 previous = first + (i + count - 1) % count;
    const i32 added = add_triangle(edge.from, edge.to, point, edge.outer_triangle, next, previous);
    Triangle &outer = triangles_[edge.outer_triangle];
    for (i32 k = 0; k < 3; k++) {
      if (outer.vertices[k] == edge.to && outer.vertices[(k + 1) % 3] == edge.from) {
        outer.neighbours[k] = added;
      }
    }
  }

  for (const i32 hidden : visible_) {
    const Array<i32> orphans = std::move(triangles_[hidden].outside);
    triangles_[hidden].outside.clear();
    for (const i32 orphan : orphans) {
      if (orphan != point) {
        assign_outside(orphan, std::size_t(first));
      }
    }
  }
  for (i32 i = first; i < i32(triangles_.size()); i++) {
    update_farthest(triangles_[i]);
  }
}

bool HullBuilder::add_point(i32 seed, i32 point)
{
  find_horizon(seed, point);
  if (order_horizon()) {
    fill_horizon(point);
    return true;
  }

  // Leave the hull as it is and drop the point.
  for (const i32 index : visible_) {
    triangles_[index].alive = true;
  }
  Triangle &triangle = triangles_[seed];
  triangle.outside.erase(std::find(triangle.outside.begin(), triangle.outside.end(), point));
  update_farthest(triangle);
  return false;
}

Array<i32> HullBuilder::triangles_by_area() const
{
  const auto squared_area = [&](i32 index) {
    const i32(&v)[3] = triangles_[index].vertices;
    const Double3 normal = cross(points_[v[1]] - points_[v[0]], points_[v[2]] - points_[v[0]]);
    return dot(normal, normal);
  };

  Array<i32> order;
  for (i32 i = 0; i < i32(triangles_.size()); i++) {
    if (triangles_[i].alive) {
      order.push_back(i);
    }
  }
  std::sort(order.begin(), order.end(), [&](i32 a, i32 b) {
    const f64 area_a = squared_area(a);
    const f64 area_b = squared_area(b);
    return area_a > area_b || (area_a == area_b && a < b);
  });
  return order;
}

// Collects the triangles around `seed` that lie in its plane.
Array<i32> HullBuilder::merge_coplanar(i32 seed, i32 group)
{
  const f64 flatness = 3e-4 * extent_;
  const Double3 normal = triangles_[seed].normal;
  const f64 offset = triangles_[seed].offset;
  const auto is_coplanar = [&](const Triangle &triangle) {
    bool coplanar = dot(triangle.normal, normal) > 0.5;
    for (const i32 vertex : triangle.vertices) {
      coplanar = coplanar && std::fabs(dot(normal, points_[vertex]) - offset) < flatness;
    }
    return coplanar;
  };

  Array<i32> members{seed};
  triangles_[seed].group = group;
  for (std::size_t i = 0; i < members.size(); i++) {
    for (i32 k = 0; k < 3; k++) {
      const i32 neighbour_index = triangles_[members[i]].neighbours[k];
      Triangle &neighbour = triangles_[neighbour_index];
      if (neighbour.group < 0 && is_coplanar(neighbour)) {
        neighbour.group = group;
        members.push_back(neighbour_index);
      }
    }
  }
  return members;
}

// Adds the outline of a group, or its single triangles when the outline is not one simple loop.
void HullBuilder::add_loops(const Array<i32> &members, i32 group, Array<Loop> &loops) const
{
  Array<std::pair<i32, i32>> boundary;
  for (const i32 member : members) {
    const Triangle &triangle = triangles_[member];
    for (i32 k = 0; k < 3; k++) {
      if (triangles_[triangle.neighbours[k]].group != group) {
        boundary.push_back({triangle.vertices[k], triangle.vertices[(k + 1) % 3]});
      }
    }
  }

  Loop loop{boundary[0].first};
  i32 next = boundary[0].second;
  while (next != loop[0] && loop.size() <= boundary.size()) {
    loop.push_back(next);
    for (const auto &[from, to] : boundary) {
      if (from == loop.back()) {
        next = to;
        break;
      }
    }
  }

  if (loop.size() == boundary.size() && loop.size() >= 3) {
    loops.push_back(std::move(loop));
    return;
  }
  for (const i32 member : members) {
    const i32(&v)[3] = triangles_[member].vertices;
    loops.push_back({v[0], v[1], v[2]});
  }
}

std::shared_ptr<detail::HullData> HullBuilder::extract()
{
  Array<Loop> loops;
  i32 group_count = 0;
  for (const i32 seed : triangles_by_area()) {
    if (triangles_[seed].group < 0) {
      const i32 group = group_count++;
      add_loops(merge_coplanar(seed, group), group, loops);
    }
  }

  // A vertex left on only two faces lies inside an edge of the merged polygons and is dropped.
  Array<i32> face_counts(points_.size(), 0);
  for (const Loop &loop : loops) {
    for (const i32 vertex : loop) {
      face_counts[vertex]++;
    }
  }

  const auto hull = detail::make_shared<detail::HullData>();
  const Vec3 center = box_.center();
  Array<i32> new_index(points_.size(), -1);
  hull->face_start.push_back(0);
  for (const Loop &loop : loops) {
    i32 corner_count = 0;
    for (const i32 vertex : loop) {
      corner_count += face_counts[vertex] > 2;
    }

    for (const i32 vertex : loop) {
      const bool inside_edge = face_counts[vertex] <= 2 && corner_count >= 3;
      if (inside_edge) {
        continue;
      }

      i32 &index = new_index[vertex];
      if (index < 0) {
        index = i32(hull->vertices[0].size());
        const Vec3 point = (points_[vertex] + Double3(center)).rounded();
        hull->vertices[0].push_back(point.x);
        hull->vertices[1].push_back(point.y);
        hull->vertices[2].push_back(point.z);
      }
      hull->face_vertices.push_back(u8(index));
    }
    hull->face_start.push_back(u16(hull->face_vertices.size()));
  }
  hull->vertex_count = i32(hull->vertices[0].size());
  return hull->finish() ? hull : nullptr;
}

} // namespace

Result<std::shared_ptr<detail::HullData>> build_hull(std::span<const Vec3> points)
{
  if (!std::all_of(points.begin(), points.end(), is_finite)) {
    return std::unexpected(make_error_code(ShapeError::not_finite));
  }

  HullBuilder builder(points);
  if (!builder.grow()) {
    return std::unexpected(make_error_code(ShapeError::flat_points));
  }

  auto hull = builder.extract();
  if (!hull) {
    return std::unexpected(make_error_code(ShapeError::broken_hull));
  }
  return hull;
}

} // namespace tumble
