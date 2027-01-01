#include "contacts/box_contact.hpp"
#include "geometry/gjk.hpp"
#include "geometry/primitives.hpp"
#include "geometry/segment_box.hpp"
#include "geometry/surface.hpp"

namespace tumble {

DistanceResult distance(const Shape &a, const Transform &pose_a, const Shape &b, const Transform &pose_b)
{
  detail::require(a.is_convex() && b.is_convex(), "distance() needs two convex shapes");
  const PointCloud cloud_a(a);
  const PointCloud cloud_b(b);
  const GjkResult closest = gjk(cloud_a, cloud_b, relative_to(pose_a, pose_b));

  DistanceResult result;
  result.distance = std::max(0.0f, closest.distance - cloud_a.radius() - cloud_b.radius());
  if (result.distance > 0) {
    result.normal = rotate(pose_a.rotation, closest.normal);
    result.point_a = pose_a * (closest.point_a + closest.normal * cloud_a.radius());
    result.point_b = pose_a * (closest.point_b - closest.normal * cloud_b.radius());
  }
  return result;
}

namespace {

// Whether two simple shapes overlap. The type of `a` must not come after that of `b`.
bool simple_shapes_overlap(const Shape &a, const Shape &b, const Transform &a_to_b)
{
  if (a.type() == ShapeType::box) {
    return boxes_overlap(b.half_extents(), a.half_extents(), a_to_b);
  }

  // Compare the distance of the cores, a centre or an axis, with the radii.
  const Vec3 center = a_to_b.position;
  const f32 radii = a.radius() + b.radius();
  const auto are_close = [&](f32 squared_distance) {
    return squared_distance <= radii * radii;
  };
  if (a.type() == ShapeType::sphere) {
    Vec3 closest{};
    if (b.type() == ShapeType::capsule) {
      closest.y = std::clamp(center.y, -b.half_height(), b.half_height());
    } else if (b.type() == ShapeType::box) {
      closest = max(-b.half_extents(), min(b.half_extents(), center));
    }
    return are_close(length_squared(center - closest));
  }

  const Vec3 half_axis = rotate(a_to_b.rotation, {0, a.half_height(), 0});
  if (b.type() == ShapeType::box) {
    return are_close(segment_box_distance(center - half_axis, center + half_axis, b.half_extents()).squared_distance);
  }
  const Segment axis_b{{0, -b.half_height(), 0}, {0, 2 * b.half_height(), 0}};
  const SegmentPoints closest = closest_points(axis_b, {center - half_axis, half_axis * 2});
  return are_close(length_squared(closest.on_a - closest.on_b));
}

bool convex_overlaps_surface(
  const Shape &convex,
  const Transform &convex_pose,
  const Shape &surface,
  const Transform &surface_pose)
{
  const Transform convex_to_surface = relative_to(surface_pose, convex_pose);
  const PointCloud cloud(convex);
  PointCloud triangle;
  const auto is_apart = [&](i32, const Vec3 corners[3], EdgeFlags) {
    triangle.set_points(corners, 3, 0);
    return gjk(triangle, cloud, convex_to_surface).distance > cloud.radius();
  };
  return !for_each_triangle(surface, convex.bounds(convex_to_surface), is_apart);
}

bool convex_overlaps_convex(const Shape &a, const Transform &pose_a, const Shape &b, const Transform &pose_b)
{
  if (a.type() > b.type()) {
    return convex_overlaps_convex(b, pose_b, a, pose_a);
  }

  if (b.type() <= ShapeType::box) {
    return simple_shapes_overlap(a, b, relative_to(pose_b, pose_a));
  }

  const PointCloud cloud_a(a);
  const PointCloud cloud_b(b);
  return gjk(cloud_a, cloud_b, relative_to(pose_a, pose_b)).distance <= cloud_a.radius() + cloud_b.radius();
}

} // namespace

bool overlaps(const Shape &a, const Transform &pose_a, const Shape &b, const Transform &pose_b)
{
  detail::require(a.is_convex() || b.is_convex(), "overlaps() needs at least one convex shape");
  if (!b.is_convex()) {
    return convex_overlaps_surface(a, pose_a, b, pose_b);
  }
  if (!a.is_convex()) {
    return convex_overlaps_surface(b, pose_b, a, pose_a);
  }
  return convex_overlaps_convex(a, pose_a, b, pose_b);
}

} // namespace tumble
