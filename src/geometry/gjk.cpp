#include "geometry/gjk.hpp"
#include "geometry/hull.hpp"
#include "geometry/primitives.hpp"
#include <bit>
#include <initializer_list>
#include <utility>

namespace tumble {

PointCloud::PointCloud(const Shape &convex_shape)
{
  set(convex_shape);
}

void PointCloud::set_borrowed(const f32 *const coordinates[3], i32 count, f32 radius)
{
  for (i32 axis = 0; axis < 3; axis++) {
    coordinates_[axis] = coordinates[axis];
  }
  count_ = count;
  radius_ = radius;
}

void PointCloud::set_points(const Vec3 *points, i32 count, f32 radius)
{
  for (i32 i = 0; i < 8; i++) {
    const Vec3 point = points[i < count ? i : 0];
    storage_[0][i] = point.x;
    storage_[1][i] = point.y;
    storage_[2][i] = point.z;
  }
  const f32 *const coordinates[3] = {storage_[0], storage_[1], storage_[2]};
  set_borrowed(coordinates, count, radius);
}

void PointCloud::set(const Shape &shape)
{
  switch (shape.type()) {
  case ShapeType::sphere: {
    const Vec3 center{};
    set_points(&center, 1, shape.radius());
    break;
  }
  case ShapeType::capsule: {
    const Vec3 ends[2] = {{0, -shape.half_height(), 0}, {0, shape.half_height(), 0}};
    set_points(ends, 2, shape.radius());
    break;
  }
  case ShapeType::box: {
    Vec3 corners[8];
    for (i32 i = 0; i < 8; i++) {
      corners[i] = box_corner(shape.half_extents(), i);
    }
    set_points(corners, 8, 0);
    break;
  }
  case ShapeType::hull: {
    const HullView hull = shape.hull_data()->view();
    set_borrowed(hull.vertices, hull.vertex_count, 0);
    break;
  }
  case ShapeType::mesh:
  case ShapeType::height_field:
    count_ = 0;
    break;
  }
}

i32 PointCloud::farthest_along(Vec3 direction) const
{
  if (count_ <= 4) {
    i32 best = 0;
    f32 best_height = dot(point(0), direction);
    for (i32 i = 1; i < count_; i++) {
      const f32 height = dot(point(i), direction);
      if (height > best_height) {
        best_height = height;
        best = i;
      }
    }
    return best;
  }

  const Vec3x8 directions(direction);
  alignas(32) f32 heights[Shape::max_hull_vertices];
  Float8 highest(-FLT_MAX);
  for (i32 i = 0; i < count_; i += 8) {
    const Vec3x8 points(
      Float8::load(coordinates_[0] + i),
      Float8::load(coordinates_[1] + i),
      Float8::load(coordinates_[2] + i));
    const Float8 height = dot(points, directions);
    height.store(heights + i);
    highest = max(highest, height);
  }

  alignas(32) f32 lanes[8];
  highest.store(lanes);
  const Float8 best_height(*std::max_element(lanes, lanes + 8));
  for (i32 i = 0; i < count_; i += 8) {
    const i32 found = move_mask(Float8::load(heights + i) >= best_height);
    if (found != 0) {
      const i32 index = i + std::countr_zero(u32(found));
      return index < count_ ? index : 0;
    }
  }
  return 0;
}

namespace {

// A vertex of B - A. The origin is inside that difference when the shapes overlap.
struct SimplexVertex {
  Vec3 on_a{};
  Vec3 on_b{};
  // on_b - on_a
  Vec3 difference{};
  // Barycentric coordinate of the point closest to the origin.
  f32 weight = 0;
  u8 index_a = 0;
  u8 index_b = 0;
};

struct Simplex {
  SimplexVertex vertices[4];
  i32 count = 0;

  Vec3 operator[](i32 index) const
  {
    return vertices[index].difference;
  }

  void keep(std::initializer_list<i32> indices, std::initializer_list<f32> weights)
  {
    SimplexVertex kept[4];
    const i32 kept_count = i32(indices.size());
    for (i32 i = 0; i < kept_count; i++) {
      kept[i] = vertices[indices.begin()[i]];
      kept[i].weight = weights.begin()[i];
    }
    for (i32 i = 0; i < kept_count; i++) {
      vertices[i] = kept[i];
    }
    count = kept_count;
  }

  bool contains(i32 index_a, i32 index_b) const
  {
    for (i32 i = 0; i < count; i++) {
      if (vertices[i].index_a == index_a && vertices[i].index_b == index_b) {
        return true;
      }
    }
    return false;
  }
};

// The functions below return the point closest to the origin and reduce the simplex to the vertices that span it.
Vec3 closest_on_edge(Simplex &simplex, i32 i, i32 j)
{
  const Vec3 a = simplex[i];
  const Vec3 b = simplex[j];
  const Vec3 edge = b - a;
  const f32 squared_length = dot(edge, edge);
  const f32 along = -dot(a, edge);
  if (along <= 0 || !(squared_length > 0)) {
    simplex.keep({i}, {1});
    return a;
  }
  if (along >= squared_length) {
    simplex.keep({j}, {1});
    return b;
  }

  const f32 fraction = along / squared_length;
  simplex.keep({i, j}, {1 - fraction, fraction});
  return a + edge * fraction;
}

Vec3 closest_on_best_edge(Simplex &simplex, i32 i, i32 j, i32 k)
{
  const Simplex original = simplex;
  Vec3 best{};
  f32 best_distance = FLT_MAX;
  for (const auto &[from, to] : {std::pair{i, j}, std::pair{i, k}, std::pair{j, k}}) {
    Simplex candidate = original;
    const Vec3 point = closest_on_edge(candidate, from, to);
    if (dot(point, point) < best_distance) {
      best_distance = dot(point, point);
      best = point;
      simplex = candidate;
    }
  }
  return best;
}

// Ericson, Real-Time Collision Detection, 5.1.5.
Vec3 closest_on_triangle(Simplex &simplex, i32 i, i32 j, i32 k)
{
  const Vec3 a = simplex[i];
  const Vec3 b = simplex[j];
  const Vec3 c = simplex[k];
  const Vec3 ab = b - a;
  const Vec3 ac = c - a;
  const f32 d1 = -dot(ab, a);
  const f32 d2 = -dot(ac, a);
  if (d1 <= 0 && d2 <= 0) {
    simplex.keep({i}, {1});
    return a;
  }

  const f32 d3 = -dot(ab, b);
  const f32 d4 = -dot(ac, b);
  if (d3 >= 0 && d4 <= d3) {
    simplex.keep({j}, {1});
    return b;
  }

  const f32 d5 = -dot(ab, c);
  const f32 d6 = -dot(ac, c);
  if (d6 >= 0 && d5 <= d6) {
    simplex.keep({k}, {1});
    return c;
  }

  // Region tests through the normal are far more accurate for slivers than products of the dots above.
  const Vec3 normal = cross(ab, ac);
  const f32 weight_c = dot(normal, cross(a, b));
  const f32 weight_a = dot(normal, cross(b, c));
  const f32 weight_b = dot(normal, cross(c, a));
  if (weight_c <= 0 && d1 >= 0 && d3 <= 0) {
    return closest_on_edge(simplex, i, j);
  }
  if (weight_b <= 0 && d2 >= 0 && d6 <= 0) {
    return closest_on_edge(simplex, i, k);
  }
  if (weight_a <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    return closest_on_edge(simplex, j, k);
  }

  const bool is_inside = weight_a > 0 && weight_b > 0 && weight_c > 0;
  if (!is_inside) {
    // Rounding made the region tests disagree.
    return closest_on_best_edge(simplex, i, j, k);
  }

  const f32 scale = 1 / (weight_a + weight_b + weight_c);
  simplex.keep({i, j, k}, {weight_a * scale, weight_b * scale, weight_c * scale});
  return normal * (dot(normal, a) / dot(normal, normal));
}

// Returns false when the origin is inside the tetrahedron.
bool closest_on_tetrahedron(Simplex &simplex, Vec3 &closest)
{
  // Three corners of each face and the vertex opposite to it.
  static constexpr i32 faces[4][4] = {{0, 1, 2, 3}, {0, 2, 3, 1}, {0, 3, 1, 2}, {1, 3, 2, 0}};
  const Simplex original = simplex;
  f32 best_distance = FLT_MAX;
  bool is_outside = false;
  for (const auto &[i, j, k, opposite] : faces) {
    const Vec3 corner = original[i];
    const Vec3 normal = cross(original[j] - corner, original[k] - corner);
    const Vec3 to_opposite = original[opposite] - corner;
    const f32 origin_side = -dot(normal, corner);
    const f32 inner_side = dot(normal, to_opposite);
    const bool is_proper_face = std::fabs(inner_side) > 1e-6f * length(normal) * length(to_opposite);
    if (origin_side * inner_side > 0 && is_proper_face) {
      continue;
    }

    is_outside = true;
    Simplex candidate = original;
    const Vec3 point = closest_on_triangle(candidate, i, j, k);
    const f32 distance = dot(point, point);
    if (distance < best_distance) {
      best_distance = distance;
      simplex = candidate;
      closest = point;
    }
  }
  return is_outside;
}

// Returns false when the origin is inside the simplex.
bool closest_on_simplex(Simplex &simplex, Vec3 &closest)
{
  switch (simplex.count) {
  case 1:
    closest = simplex[0];
    return true;
  case 2:
    closest = closest_on_edge(simplex, 0, 1);
    return true;
  case 3:
    closest = closest_on_triangle(simplex, 0, 1, 2);
    return true;
  default:
    return closest_on_tetrahedron(simplex, closest);
  }
}

} // namespace

GjkResult gjk(const PointCloud &a, const PointCloud &b, const Transform &b_to_a, GjkCache *cache)
{
  const Mat3 rotation = to_mat3(b_to_a.rotation);
  Simplex simplex;
  const auto add_vertex = [&](i32 index_a, i32 index_b) {
    SimplexVertex &vertex = simplex.vertices[simplex.count++];
    vertex.index_a = u8(index_a);
    vertex.index_b = u8(index_b);
    vertex.weight = 1;
    vertex.on_a = a.point(index_a);
    vertex.on_b = rotation * b.point(index_b) + b_to_a.position;
    vertex.difference = vertex.on_b - vertex.on_a;
  };
  if (cache && cache->count > 0) {
    for (i32 i = 0; i < cache->count; i++) {
      add_vertex(cache->a[i], cache->b[i]);
    }
  } else {
    add_vertex(0, 0);
  }

  Vec3 closest{};
  bool is_separated = closest_on_simplex(simplex, closest);
  // Squared size of the largest vertex, to judge what counts as zero.
  f32 squared_scale = 0;
  for (i32 i = 0; i < simplex.count; i++) {
    squared_scale = std::max(squared_scale, dot(simplex[i], simplex[i]));
  }

  constexpr i32 iteration_limit = 32;
  Simplex best = simplex;
  f32 best_distance = is_separated ? dot(closest, closest) : 0;
  for (i32 iteration = 0; is_separated && iteration < iteration_limit; iteration++) {
    const f32 squared_distance = dot(closest, closest);
    if (squared_distance <= 1e-12f * squared_scale) {
      is_separated = false;
      break;
    }

    const i32 index_a = a.farthest_along(closest);
    const i32 index_b = b.farthest_along(transpose_mul(rotation, -closest));
    if (simplex.contains(index_a, index_b)) {
      break;
    }

    add_vertex(index_a, index_b);
    const Vec3 added = simplex[simplex.count - 1];
    squared_scale = std::max(squared_scale, dot(added, added));

    // dot(closest, added) / |closest| is a lower bound of the distance. Stop when it meets the upper bound |closest|.
    if (squared_distance - dot(closest, added) <= 1e-6f * squared_distance) {
      simplex.count--;
      break;
    }

    is_separated = closest_on_simplex(simplex, closest);
    if (!is_separated) {
      break;
    }

    const f32 next_distance = dot(closest, closest);
    if (next_distance >= best_distance) {
      // No progress is left at this precision.
      simplex = best;
      break;
    }
    best = simplex;
    best_distance = next_distance;
  }

  if (cache) {
    cache->count = u8(std::min(simplex.count, 4));
    for (i32 i = 0; i < cache->count; i++) {
      cache->a[i] = simplex.vertices[i].index_a;
      cache->b[i] = simplex.vertices[i].index_b;
    }
  }

  GjkResult result;
  if (!is_separated) {
    return result;
  }

  closest = {};
  for (i32 i = 0; i < simplex.count; i++) {
    const SimplexVertex &vertex = simplex.vertices[i];
    result.point_a += vertex.on_a * vertex.weight;
    result.point_b += vertex.on_b * vertex.weight;
    closest += vertex.difference * vertex.weight;
  }
  result.normal = normalize(closest);
  const bool has_normal = !(result.normal == Vec3{});
  result.distance = has_normal ? length(closest) : 0;
  return result;
}

} // namespace tumble
