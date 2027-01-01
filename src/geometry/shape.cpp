#include <tumble/shape.hpp>
#include "geometry/hull.hpp"
#include "geometry/primitives.hpp"
#include "geometry/surface.hpp"
#include <algorithm>

namespace tumble {
namespace {

class ShapeErrorCategory final : public std::error_category {
public:
  const char *name() const noexcept override
  {
    return "tumble.shape";
  }

  std::string message(int value) const override
  {
    switch (static_cast<ShapeError>(value)) {
    case ShapeError::not_finite:
      return "a coordinate is infinite or not a number";
    case ShapeError::flat_points:
      return "a hull needs at least four points that don't lie in one plane";
    case ShapeError::broken_hull:
      return "the hull is too thin to enclose a volume";
    case ShapeError::incomplete_triangle:
      return "the number of indices is not a multiple of three";
    case ShapeError::index_out_of_range:
      return "an index refers to a vertex that doesn't exist";
    case ShapeError::no_triangles:
      return "no triangle has an area";
    case ShapeError::too_few_samples:
      return "a height field needs at least two columns and two rows";
    case ShapeError::wrong_sample_count:
      return "the number of heights is not columns * rows";
    case ShapeError::bad_scale:
      return "the scale is zero, not finite or out of range";
    case ShapeError::uneven_scale:
      return "spheres and capsules need the same scale on every axis";
    case ShapeError::mirrored_height_field:
      return "height fields can only be mirrored in y";
    }
    return "unknown shape error";
  }
};

bool is_valid_size(f32 size)
{
  return size > 0 && std::isfinite(size);
}

bool is_valid_size(Vec3 size)
{
  return is_valid_size(size.x) && is_valid_size(size.y) && is_valid_size(size.z);
}

} // namespace

std::error_code make_error_code(ShapeError error) noexcept
{
  static const ShapeErrorCategory category;
  return {static_cast<int>(error), category};
}

Shape Shape::sphere(f32 radius)
{
  detail::require(is_valid_size(radius), "the radius of a sphere must be positive and finite");
  Shape shape;
  shape.type_ = ShapeType::sphere;
  shape.radius_ = radius;
  shape.half_ = Vec3::splat(radius);
  return shape;
}

Shape Shape::capsule(f32 radius, f32 half_height)
{
  detail::require(is_valid_size(radius), "the radius of a capsule must be positive and finite");
  detail::require(is_valid_size(half_height), "the half height of a capsule must be positive and finite");
  Shape shape;
  shape.type_ = ShapeType::capsule;
  shape.radius_ = radius;
  shape.half_ = {0, half_height, 0};
  return shape;
}

Shape Shape::box(Vec3 half_extents)
{
  detail::require(is_valid_size(half_extents), "the half extents of a box must be positive and finite");
  Shape shape;
  shape.type_ = ShapeType::box;
  shape.half_ = half_extents;
  return shape;
}

Shape Shape::cylinder(f32 radius, f32 half_height, i32 sides)
{
  detail::require(is_valid_size(radius), "the radius of a cylinder must be positive and finite");
  detail::require(is_valid_size(half_height), "the half height of a cylinder must be positive and finite");
  sides = std::clamp(sides, 3, max_hull_vertices / 2);
  Array<Vec3> points;
  for (i32 i = 0; i < sides; i++) {
    const detail::SineCosine direction = detail::sine_cosine(2 * pi * f32(i) / f32(sides));
    points.push_back({radius * direction.cosine, -half_height, radius * direction.sine});
    points.push_back({radius * direction.cosine, half_height, radius * direction.sine});
  }

  const Result<Shape> shape = hull(points);
  detail::require(shape.has_value(), "the sizes of a cylinder differ too much");
  return *shape;
}

Shape Shape::cone(f32 radius, f32 half_height, i32 sides)
{
  detail::require(is_valid_size(radius), "the radius of a cone must be positive and finite");
  detail::require(is_valid_size(half_height), "the half height of a cone must be positive and finite");
  sides = std::clamp(sides, 3, max_hull_vertices - 1);
  Array<Vec3> points{{0, half_height, 0}};
  for (i32 i = 0; i < sides; i++) {
    const detail::SineCosine direction = detail::sine_cosine(2 * pi * f32(i) / f32(sides));
    points.push_back({radius * direction.cosine, -half_height, radius * direction.sine});
  }

  const Result<Shape> shape = hull(points);
  detail::require(shape.has_value(), "the sizes of a cone differ too much");
  return *shape;
}

Result<Shape> Shape::hull(std::span<const Vec3> points)
{
  auto hull = build_hull(points);
  if (!hull) {
    return std::unexpected(hull.error());
  }

  Shape shape;
  shape.type_ = ShapeType::hull;
  shape.hull_ = *std::move(hull);
  return shape;
}

Result<Shape> Shape::mesh(std::span<const Vec3> vertices, std::span<const u32> indices, const MeshOptions &options)
{
  if (indices.size() % 3 != 0) {
    return std::unexpected(make_error_code(ShapeError::incomplete_triangle));
  }
  if (!std::all_of(vertices.begin(), vertices.end(), is_finite)) {
    return std::unexpected(make_error_code(ShapeError::not_finite));
  }
  const auto is_out_of_range = [&](u32 index) {
    return index >= vertices.size();
  };
  if (std::any_of(indices.begin(), indices.end(), is_out_of_range)) {
    return std::unexpected(make_error_code(ShapeError::index_out_of_range));
  }

  auto mesh = detail::make_shared<detail::MeshData>();
  mesh->options = options;
  mesh->vertices.assign(vertices.begin(), vertices.end());
  for (std::size_t i = 0; i < indices.size(); i += 3) {
    const Vec3 a = vertices[indices[i]];
    const Vec3 b = vertices[indices[i + 1]];
    const Vec3 c = vertices[indices[i + 2]];
    const f32 longest = std::max(length_squared(b - a), std::max(length_squared(c - b), length_squared(a - c)));
    const bool has_normal = length(cross(b - a, c - a)) > 1e-6f * longest;
    if (!has_normal) {
      continue;
    }

    mesh->indices.insert(mesh->indices.end(), {indices[i], indices[i + 1], indices[i + 2]});
    mesh->original_triangle.push_back(u32(i / 3));
  }
  if (mesh->indices.empty()) {
    return std::unexpected(make_error_code(ShapeError::no_triangles));
  }
  mesh->build();

  Shape shape;
  shape.type_ = ShapeType::mesh;
  shape.mesh_ = std::move(mesh);
  return shape;
}

Result<Shape> Shape::height_field(const HeightFieldOptions &options)
{
  auto field = build_height_field(options);
  if (!field) {
    return std::unexpected(field.error());
  }

  Shape shape;
  shape.type_ = ShapeType::height_field;
  shape.field_ = *std::move(field);
  return shape;
}

Result<Shape> Shape::scaled(Vec3 scale) const
{
  const bool is_usable = is_finite(scale) && scale.x != 0 && scale.y != 0 && scale.z != 0;
  if (!is_usable) {
    return std::unexpected(make_error_code(ShapeError::bad_scale));
  }

  switch (type_) {
  case ShapeType::sphere:
  case ShapeType::capsule:
    return scaled_round(abs(scale));
  case ShapeType::box: {
    const Vec3 half_extents = mul(half_, abs(scale));
    if (!is_valid_size(half_extents)) {
      return std::unexpected(make_error_code(ShapeError::bad_scale));
    }
    return box(half_extents);
  }
  case ShapeType::hull:
    return scaled_hull(scale);
  case ShapeType::mesh:
    return scaled_mesh(scale);
  case ShapeType::height_field:
    break;
  }

  if (scale.x < 0 || scale.z < 0) {
    return std::unexpected(make_error_code(ShapeError::mirrored_height_field));
  }
  HeightFieldOptions options;
  options.columns = field_->columns;
  options.rows = field_->rows;
  options.heights = field_->heights;
  options.scale = {field_->cell_x * scale.x, scale.y, field_->cell_z * scale.z};
  options.raycast_side = field_->raycast_side;
  options.smooth_edge_angle = field_->smooth_edge_angle;
  return height_field(options);
}

// Takes the magnitude of the scale, because mirroring doesn't change a sphere or capsule.
Result<Shape> Shape::scaled_round(Vec3 scale) const
{
  const f32 tolerance = 1e-5f * scale.x;
  const bool is_uneven = std::fabs(scale.x - scale.y) > tolerance || std::fabs(scale.x - scale.z) > tolerance;
  if (is_uneven) {
    return std::unexpected(make_error_code(ShapeError::uneven_scale));
  }

  const f32 radius = radius_ * scale.x;
  const f32 half_height = half_.y * scale.x;
  if (!is_valid_size(radius) || !is_valid_size(half_height)) {
    return std::unexpected(make_error_code(ShapeError::bad_scale));
  }
  return type_ == ShapeType::sphere ? sphere(radius) : capsule(radius, half_height);
}

Result<Shape> Shape::scaled_hull(Vec3 scale) const
{
  auto hull = detail::make_shared<detail::HullData>(*hull_);
  for (i32 axis = 0; axis < 3; axis++) {
    for (f32 &coordinate : hull->vertices[axis]) {
      coordinate *= scale[axis];
    }
  }

  const bool is_mirrored = scale.x * scale.y * scale.z < 0;
  if (is_mirrored) {
    // Keep the loops counter-clockwise.
    const auto loops = hull->face_vertices.begin();
    for (i32 face = 0; face < hull->face_count; face++) {
      std::reverse(loops + hull->face_start[face], loops + hull->face_start[face + 1]);
    }
  }
  if (!hull->finish()) {
    return std::unexpected(make_error_code(ShapeError::bad_scale));
  }

  Shape shape = *this;
  shape.hull_ = std::move(hull);
  return shape;
}

Result<Shape> Shape::scaled_mesh(Vec3 scale) const
{
  auto mesh = detail::make_shared<detail::MeshData>(*mesh_);
  for (Vec3 &vertex : mesh->vertices) {
    vertex = mul(vertex, scale);
  }
  if (!std::all_of(mesh->vertices.begin(), mesh->vertices.end(), is_finite)) {
    return std::unexpected(make_error_code(ShapeError::bad_scale));
  }

  const bool is_mirrored = scale.x * scale.y * scale.z < 0;
  if (is_mirrored) {
    // Keep the triangles counter-clockwise.
    for (std::size_t i = 0; i < mesh->indices.size(); i += 3) {
      std::swap(mesh->indices[i + 1], mesh->indices[i + 2]);
    }
  }
  mesh->build();

  Shape shape = *this;
  shape.mesh_ = std::move(mesh);
  return shape;
}

i32 Shape::vertex_count() const
{
  if (hull_) {
    return hull_->vertex_count;
  }
  return mesh_ ? i32(mesh_->vertices.size()) : 0;
}

Vec3 Shape::vertex(i32 index) const
{
  detail::require(index >= 0 && index < vertex_count(), "a vertex index is out of range");
  return hull_ ? hull_->vertex(index) : mesh_->vertices[index];
}

i32 Shape::triangle_count() const
{
  if (mesh_) {
    return mesh_->triangle_count();
  }
  return field_ ? field_->triangle_count() : 0;
}

void Shape::triangle(i32 index, Vec3 corners[3]) const
{
  detail::require(index >= 0 && index < triangle_count(), "a triangle index is out of range");
  if (mesh_) {
    mesh_->triangle(index, corners);
  } else {
    field_->triangle(index, corners);
  }
}

namespace {

Aabb hull_bounds(const HullView &hull, const Transform &pose)
{
  const Mat3 rotation = to_mat3(pose.rotation);
  Float8 lowest[3] = {FLT_MAX, FLT_MAX, FLT_MAX};
  Float8 highest[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
  for (i32 i = 0; i < hull.vertex_count; i += 8) {
    const Vec3x8 vertices = hull.vertices_at(i);
    for (i32 axis = 0; axis < 3; axis++) {
      const Vec3 row{rotation.c0[axis], rotation.c1[axis], rotation.c2[axis]};
      const Float8 position = dot(vertices, Vec3x8(row));
      lowest[axis] = min(lowest[axis], position);
      highest[axis] = max(highest[axis], position);
    }
  }

  Aabb box;
  for (i32 axis = 0; axis < 3; axis++) {
    alignas(32) f32 lo[8];
    alignas(32) f32 hi[8];
    lowest[axis].store(lo);
    highest[axis].store(hi);
    box.lo[axis] = *std::min_element(lo, lo + 8) + pose.position[axis];
    box.hi[axis] = *std::max_element(hi, hi + 8) + pose.position[axis];
  }
  return box;
}

} // namespace

Aabb Shape::bounds(const Transform &pose) const
{
  switch (type_) {
  case ShapeType::sphere:
    return {pose.position - half_, pose.position + half_};
  case ShapeType::capsule: {
    const Vec3 extents = abs(rotate(pose.rotation, {0, half_.y, 0})) + Vec3::splat(radius_);
    return {pose.position - extents, pose.position + extents};
  }
  case ShapeType::box:
    return transform_box(pose, {-half_, half_});
  case ShapeType::hull:
    return hull_bounds(hull_->view(), pose);
  case ShapeType::mesh:
    return transform_box(pose, mesh_->box);
  case ShapeType::height_field:
    return transform_box(pose, field_->box);
  }
  return {};
}

bool Shape::contains(Vec3 point, const Transform &pose) const
{
  const Vec3 p = inverse_transform(pose, point);
  switch (type_) {
  case ShapeType::sphere:
    return dot(p, p) <= radius_ * radius_;
  case ShapeType::capsule: {
    const Vec3 from_axis{p.x, p.y - std::clamp(p.y, -half_.y, half_.y), p.z};
    return dot(from_axis, from_axis) <= radius_ * radius_;
  }
  case ShapeType::box:
    return std::fabs(p.x) <= half_.x && std::fabs(p.y) <= half_.y && std::fabs(p.z) <= half_.z;
  case ShapeType::hull: {
    const HullView hull = hull_->view();
    for (i32 face = 0; face < hull.face_count; face++) {
      if (dot(hull.normal(face), p) > hull.offset(face)) {
        return false;
      }
    }
    return true;
  }
  case ShapeType::mesh:
  case ShapeType::height_field:
    return false;
  }
  return false;
}

} // namespace tumble
