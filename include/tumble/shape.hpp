#pragma once

#include <tumble/math.hpp>
#include <tumble/memory.hpp>
#include <tumble/result.hpp>
#include <memory>
#include <optional>
#include <span>

namespace tumble {

namespace detail {

struct HullData;
struct MeshData;
struct HeightFieldData;

} // namespace detail

/// Why a shape could not be built from the given data.
enum class ShapeError {
  not_finite = 1,
  flat_points,
  broken_hull,
  incomplete_triangle,
  index_out_of_range,
  no_triangles,
  too_few_samples,
  wrong_sample_count,
  bad_scale,
  uneven_scale,
  mirrored_height_field
};

std::error_code make_error_code(ShapeError error) noexcept;

struct MassProperties {
  f32 mass = 0;
  /// Centre of mass.
  Vec3 center{};
  /// Full inertia tensor about the centre of mass.
  Mat3 inertia = Mat3::zero();
};

/// Mass properties of two rigidly attached objects.
MassProperties combine(const MassProperties &a, const MassProperties &b);

/// Mass properties after moving the object by `pose`.
MassProperties transformed(const MassProperties &properties, const Transform &pose);

struct Ray {
  Vec3 origin{};
  /// Need not be normalized.
  Vec3 direction{};
  /// The ray ends at origin + direction * max_fraction.
  f32 max_fraction = 1;

  static Ray between(Vec3 from, Vec3 to)
  {
    return {from, to - from, 1};
  }
};

struct ShapeHit {
  Vec3 point{};
  /// Unit surface normal on the side the ray came from.
  Vec3 normal{};
  /// point == origin + direction * fraction
  f32 fraction = 0;
  /// Triangle of a mesh or height field, -1 for other shapes.
  i32 triangle = -1;
};

enum class ShapeType : u8 {
  sphere,
  capsule,
  box,
  hull,
  mesh,
  height_field
};

/// The sides of a triangle that rays can hit. Contacts always form on the front side only.
enum class RaycastSide : u8 {
  front,
  back,
  both
};

struct MeshOptions {
  RaycastSide raycast_side = RaycastSide::front;
  /// Edges between triangles whose normals differ by less than this never produce a contact normal of their own. That
  /// keeps objects from catching on the seams of a flat surface.
  f32 smooth_edge_angle = radians(5.0f);
};

struct HeightFieldOptions {
  /// Samples along x, at least 2.
  i32 columns = 0;
  /// Samples along z, at least 2.
  i32 rows = 0;
  /// columns * rows samples, row by row: heights[z * columns + x]. Copied.
  std::span<const f32> heights;
  /// Cell size along x and z, height multiplier along y.
  Vec3 scale{1, 1, 1};
  RaycastSide raycast_side = RaycastSide::front;
  /// See MeshOptions.
  f32 smooth_edge_angle = radians(5.0f);
};

/// An immutable collision shape. Copies are cheap and share their geometry, also between threads.
///
/// Shapes described by a few sizes are returned directly, and their sizes must be positive. Shapes built from data
/// return a ShapeError when the data describes no usable shape.
class Shape {
public:
  /// Most vertices kept in a hull. Denser input is simplified, keeping the most extreme points.
  static constexpr i32 max_hull_vertices = 128;

  static Shape sphere(f32 radius);

  /// A capsule along the local y axis. `half_height` is half the distance between the centres of its two caps.
  static Shape capsule(f32 radius, f32 half_height);

  static Shape box(Vec3 half_extents);

  /// A hull with flat sides that approximates a cylinder along the local y axis, centred on the origin.
  static Shape cylinder(f32 radius, f32 half_height, i32 sides = 16);

  /// A hull that approximates a cone pointing along +y, centred on the origin.
  static Shape cone(f32 radius, f32 half_height, i32 sides = 16);

  /// The convex hull of any points that don't all lie in one plane.
  static Result<Shape> hull(std::span<const Vec3> points);

  /// A triangle surface that collides with every convex shape. Counter-clockwise triangles face outward; triangles
  /// without an area are skipped. Copies its input.
  static Result<Shape> mesh(
    std::span<const Vec3> vertices,
    std::span<const u32> indices,
    const MeshOptions &options = {});

  /// A regular grid of heights facing +y, centred on the origin in x and z.
  static Result<Shape> height_field(const HeightFieldOptions &options);

  /// A copy scaled about the local origin. Spheres and capsules need the same scale on every axis. Negative scales
  /// mirror the shape; height fields can only be mirrored in y.
  Result<Shape> scaled(Vec3 scale) const;

  ShapeType type() const
  {
    return type_;
  }

  /// Whether the shape is solid, which is everything except meshes and height fields.
  bool is_convex() const
  {
    return type_ <= ShapeType::hull;
  }

  /// Radius of a sphere or capsule.
  f32 radius() const
  {
    return radius_;
  }

  /// Half the distance between the cap centres of a capsule.
  f32 half_height() const
  {
    return half_.y;
  }

  /// Half extents of a box.
  Vec3 half_extents() const
  {
    return half_;
  }

  /// Number of vertices of a hull or mesh, 0 for other shapes.
  i32 vertex_count() const;
  Vec3 vertex(i32 index) const;

  /// Number of triangles of a mesh or height field, 0 for other shapes.
  i32 triangle_count() const;
  void triangle(i32 index, Vec3 corners[3]) const;

  f32 volume() const;
  MassProperties mass_properties(f32 density) const;
  Aabb bounds(const Transform &pose = {}) const;

  /// The first hit along the ray. A ray that starts inside a convex shape doesn't hit it.
  std::optional<ShapeHit> raycast(const Ray &ray, const Transform &pose = {}) const;

  /// Whether the point is inside. Meshes and height fields have no inside.
  bool contains(Vec3 point, const Transform &pose = {}) const;

  // Geometry for Tumble's own code; null when the shape is of another type.
  const detail::HullData *hull_data() const
  {
    return hull_.get();
  }

  const detail::MeshData *mesh_data() const
  {
    return mesh_.get();
  }

  const detail::HeightFieldData *height_field_data() const
  {
    return field_.get();
  }

private:
  Shape() = default;

  Result<Shape> scaled_round(Vec3 scale) const;
  Result<Shape> scaled_hull(Vec3 scale) const;
  Result<Shape> scaled_mesh(Vec3 scale) const;

  ShapeType type_ = ShapeType::sphere;
  f32 radius_ = 0;
  Vec3 half_{};
  std::shared_ptr<const detail::HullData> hull_;
  std::shared_ptr<const detail::MeshData> mesh_;
  std::shared_ptr<const detail::HeightFieldData> field_;
};

struct DistanceResult {
  /// 0 when the shapes overlap. The other members are valid only when this is positive.
  f32 distance = 0;
  /// Closest point on each shape.
  Vec3 point_a{};
  Vec3 point_b{};
  /// Unit vector from A to B.
  Vec3 normal{};
};

/// Distance between two convex shapes.
DistanceResult distance(const Shape &a, const Transform &pose_a, const Shape &b, const Transform &pose_b);

/// Whether two shapes overlap. At least one of them must be convex.
bool overlaps(const Shape &a, const Transform &pose_a, const Shape &b, const Transform &pose_b);

struct ContactPoint {
  /// World position halfway between the two surfaces.
  Vec3 position{};
  /// Negative when penetrating.
  f32 separation = 0;
  /// Total impulse of the last step in N s. Zero in query results.
  f32 normal_impulse = 0;
};

struct ContactManifold {
  /// Unit vector from the first to the second object.
  Vec3 normal{};
  i32 point_count = 0;
  ContactPoint points[4];
};

/// Contact points between two shapes, including points that are up to `margin` apart. At least one shape must be
/// convex.
Array<ContactManifold> collide(
  const Shape &a,
  const Transform &pose_a,
  const Shape &b,
  const Transform &pose_b,
  f32 margin = 0);

} // namespace tumble

template <>
struct std::is_error_code_enum<tumble::ShapeError> : std::true_type {};
