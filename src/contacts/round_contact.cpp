#include "contacts/round_contact.hpp"
#include "core/scratch.hpp"
#include "geometry/segment_box.hpp"
#include "geometry/small_hull.hpp"
#include "geometry/primitives.hpp"

namespace tumble {
namespace {

// Ids of contact points. They only have to differ between the kinds of contact that one pair can have.
constexpr u32 first_end_id = 1;
constexpr u32 second_end_id = 2;
constexpr u32 capsule_point_id = 3;
constexpr u32 closest_point_id = 7;
constexpr u32 edge_id = 8;
constexpr u32 deepest_point_id = 9;

} // namespace

RoundCore::RoundCore(const Shape &shape, const Transform &pose) : points{pose.position, pose.position}
{
  radius = shape.radius();
  if (shape.type() == ShapeType::capsule) {
    const Vec3 half_axis = rotate(pose.rotation, {0, shape.half_height(), 0});
    points[0] = pose.position - half_axis;
    points[1] = pose.position + half_axis;
    count = 2;
  }
}

LocalManifold collide_spheres(Vec3 center_b, f32 radius_a, f32 radius_b, f32 margin)
{
  LocalManifold manifold;
  const f32 reach = radius_a + radius_b + margin;
  if (dot(center_b, center_b) > reach * reach) {
    return manifold;
  }

  const Vec3 normal = normalize(center_b, {0, 1, 0});
  manifold.set_point(normal, normal * radius_a, center_b - normal * radius_b, 1);
  return manifold;
}

LocalManifold collide_sphere_capsule(const Shape &sphere, const Shape &capsule, const Transform &b_to_a, f32 margin)
{
  const Vec3 half_axis = rotate(b_to_a.rotation, {0, capsule.half_height(), 0});
  const f32 along = std::clamp(-dot(b_to_a.position, half_axis) / dot(half_axis, half_axis), -1.0f, 1.0f);
  return collide_spheres(b_to_a.position + half_axis * along, sphere.radius(), capsule.radius(), margin);
}

namespace {

// Nearly parallel capsules touch along a line. Uses both ends of the interval that they share on the axis of A.
LocalManifold collide_parallel_capsules(
  const Segment &axis_a,
  f32 radius_a,
  const Segment &axis_b,
  f32 radius_b,
  Vec3 normal,
  f32 margin)
{
  const f32 end_a = -axis_a.start.y;
  const f32 end_b = axis_b.start.y + axis_b.direction.y;
  const f32 lowest = std::max(axis_a.start.y, std::min(axis_b.start.y, end_b));
  const f32 highest = std::min(end_a, std::max(axis_b.start.y, end_b));
  LocalManifold manifold;
  if (!(highest - lowest > 0.1f * std::min(radius_a, radius_b))) {
    return manifold;
  }

  LocalPoint points[2];
  i32 count = 0;
  for (const f32 y : {lowest, highest}) {
    const Vec3 on_a{0, y, 0};
    const Vec3 on_b = axis_b.start + axis_b.direction * ((y - axis_b.start.y) / axis_b.direction.y);
    const f32 separation = dot(on_b - on_a, normal) - radius_a - radius_b;
    if (separation <= margin) {
      const Vec3 middle = on_a + normal * (radius_a + separation * 0.5f);
      points[count++] = {middle, separation, y == lowest ? first_end_id : second_end_id};
    }
  }
  manifold.normal = normal;
  manifold.set_points(points, count);
  return manifold;
}

} // namespace

LocalManifold collide_capsules(const Shape &a, const Shape &b, const Transform &b_to_a, f32 margin)
{
  const f32 radius_a = a.radius();
  const f32 radius_b = b.radius();
  const Vec3 half_axis_b = rotate(b_to_a.rotation, {0, b.half_height(), 0});
  const Segment axis_a{{0, -a.half_height(), 0}, {0, 2 * a.half_height(), 0}};
  const Segment axis_b{b_to_a.position - half_axis_b, half_axis_b * 2};
  const SegmentPoints closest = closest_points(axis_a, axis_b);
  const Vec3 offset = closest.on_b - closest.on_a;
  const f32 squared_distance = dot(offset, offset);
  const f32 reach = radius_a + radius_b + margin;
  if (squared_distance > reach * reach) {
    return {};
  }

  const Vec3 unit_a{0, 1, 0};
  const Vec3 unit_b = normalize(axis_b.direction);
  const bool axes_cross = squared_distance < 1e-12f * reach * reach;
  const Vec3 normal = axes_cross ? normalize(cross(unit_a, unit_b), perpendicular(unit_a)) : normalize(offset);

  const bool is_parallel = std::fabs(dot(unit_a, unit_b)) > 0.996f && std::fabs(dot(normal, unit_a)) < 0.1f;
  if (is_parallel) {
    const LocalManifold manifold = collide_parallel_capsules(axis_a, radius_a, axis_b, radius_b, normal, margin);
    if (manifold.count > 0) {
      return manifold;
    }
  }

  LocalManifold manifold;
  manifold.set_point(normal, closest.on_a + normal * radius_a, closest.on_b - normal * radius_b, capsule_point_id);
  return manifold;
}

LocalManifold collide_sphere_box(Vec3 center, f32 radius, Vec3 half_extents, f32 margin)
{
  LocalManifold manifold;
  const Vec3 closest = max(-half_extents, min(half_extents, center));
  const Vec3 offset = center - closest;
  const f32 squared_distance = dot(offset, offset);
  if (squared_distance > (radius + margin) * (radius + margin)) {
    return manifold;
  }

  const bool center_is_outside = squared_distance > 1e-10f * radius * radius;
  if (center_is_outside) {
    const Vec3 normal = normalize(-offset);
    manifold.set_point(normal, center + normal * radius, closest, 1);
    return manifold;
  }

  // Push the sphere out through the nearest face.
  const Vec3 depth = half_extents - abs(center);
  const i32 shallower = depth.x < depth.y ? 0 : 1;
  const i32 axis = depth[shallower] < depth.z ? shallower : 2;
  Vec3 normal{};
  Vec3 on_box = center;
  normal[axis] = center[axis] > 0 ? -1.0f : 1.0f;
  on_box[axis] = -normal[axis] * half_extents[axis];
  manifold.set_point(normal, center + normal * radius, on_box, 1);
  return manifold;
}

namespace {

struct FaceSeparation {
  i32 face = 0;
  f32 separation = -FLT_MAX;
};

FaceSeparation deepest_face(const HullView &hull, Vec3 point)
{
  alignas(32) f32 separations[2 * Shape::max_hull_vertices];
  const Vec3x8 points(point);
  for (i32 i = 0; i < hull.face_count; i += 8) {
    const Vec3x8 normals = hull.normals_at(i);
    const Float8 rest = madd(normals.y, points.y, normals.z * points.z);
    msub(normals.x, points.x, hull.offsets_at(i) - rest).store(separations + i);
  }
  const i32 face = i32(std::max_element(separations, separations + hull.face_count) - separations);
  return {face, separations[face]};
}

// Cuts a segment off at the sides of a face. Returns false when nothing is left.
bool clip_to_face(const Face &face, Vec3 &start, Vec3 &end)
{
  const Vec3 direction = end - start;
  f32 enter = 0;
  f32 exit = 1;
  Vec3 corner = face.corners.back();
  for (const Vec3 &next_corner : face.corners) {
    const Vec3 outward = cross(next_corner - corner, face.normal);
    const f32 distance = dot(outward, start - corner);
    const f32 speed = dot(outward, direction);
    corner = next_corner;
    const bool is_parallel = std::fabs(speed) < 1e-12f;
    if (is_parallel) {
      if (distance > 1e-6f * dot(outward, outward)) {
        return false;
      }
    } else if (speed > 0) {
      exit = std::min(exit, -distance / speed);
    } else {
      enter = std::max(enter, -distance / speed);
    }
  }
  if (enter > exit) {
    return false;
  }

  end = start + direction * exit;
  start = start + direction * enter;
  return true;
}

LocalManifold collide_core_hull_face(const RoundCore &core, const HullView &hull, i32 face, f32 margin)
{
  Scratch<Vec3, Shape::max_hull_vertices> corners;
  i32 count = 0;
  for (i32 i = hull.face_start[face]; i < hull.face_start[face + 1]; i++) {
    corners[count++] = hull.vertex(hull.face_vertices[i]);
  }
  return collide_core_face(core, {hull.normal(face), {corners.data(), std::size_t(count)}}, margin);
}

// The cores don't touch, so the closest points are the contact, or the face around them for a capsule that lies flat.
LocalManifold collide_near_core(const RoundCore &core, const HullView &hull, const GjkResult &closest, f32 margin)
{
  if (core.count == 2) {
    f32 best_alignment = cos_face_contact;
    i32 best_face = -1;
    for (i32 face = 0; face < hull.face_count; face++) {
      const f32 alignment = -dot(hull.normal(face), closest.normal);
      if (alignment > best_alignment) {
        best_alignment = alignment;
        best_face = face;
      }
    }
    if (best_face >= 0) {
      const LocalManifold manifold = collide_core_hull_face(core, hull, best_face, margin);
      if (manifold.count > 0) {
        return manifold;
      }
    }
  }
  return touch_core(core, {closest.point_a, closest.point_b, closest.normal});
}

struct EdgeSeparation {
  i32 edge = -1;
  f32 separation = -FLT_MAX;
  // Out of the hull.
  Vec3 axis{};
};

// The best separating axis between the axis of a capsule and the edges of a hull.
EdgeSeparation deepest_edge(const RoundCore &core, const HullView &hull, HullKind kind)
{
  const Vec3 capsule_axis = core.last() - core.first();
  EdgeSeparation best;
  for (i32 edge = 0; edge < hull.edge_count; edge++) {
    const Vec3 direction = hull.edge_vector(edge_direction, edge);
    const Vec3 point = hull.edge_vector(edge_point, edge);
    const Vec3 unnormalized = cross(capsule_axis, direction);
    const f32 axis_length = length(unnormalized);
    const bool is_parallel = axis_length < 1e-3f * length(capsule_axis) * length(direction);
    if (is_parallel) {
      continue;
    }

    const Vec3 first_normal = hull.edge_vector(edge_first_normal, edge);
    const Vec3 second_normal = hull.edge_vector(edge_second_normal, edge);
    Vec3 axis = unnormalized * (1 / axis_length);
    const bool points_inward = dot(axis, first_normal + second_normal) < 0 ||
      (kind == HullKind::triangle && dot(axis, point - hull.center) < 0);
    if (points_inward) {
      axis = -axis;
    }

    // The axis supports the edge only when it lies between the two adjacent face normals. Both tangents point there.
    const Vec3 first_tangent = cross(first_normal, direction);
    const Vec3 second_tangent = cross(direction, second_normal);
    const bool is_supporting = !(dot(axis, first_tangent) * dot(second_normal, first_tangent) < 0) &&
      !(dot(axis, second_tangent) * dot(first_normal, second_tangent) < 0);
    if (!is_supporting) {
      continue;
    }

    const f32 separation = dot(axis, core.first() - point);
    if (separation > best.separation) {
      best = {edge, separation, axis};
    }
  }
  return best;
}

// The core itself penetrates, so find the axis along which it gets out soonest.
LocalManifold collide_deep_core(const RoundCore &core, const HullView &hull, HullKind kind, f32 margin)
{
  FaceSeparation best_face;
  if (core.count == 1) {
    best_face.face = kind == HullKind::triangle ? 0 : deepest_face(hull, core.first()).face;
  } else {
    const i32 face_count = kind == HullKind::triangle ? 1 : hull.face_count;
    for (i32 face = 0; face < face_count; face++) {
      const Vec3 normal = hull.normal(face);
      const f32 lowest = std::min(dot(normal, core.first()), dot(normal, core.last()));
      const f32 separation = lowest - hull.offset(face);
      if (separation > best_face.separation) {
        best_face = {face, separation};
      }
    }

    // A face gives two contact points, so an edge has to be clearly better.
    const EdgeSeparation best_edge = deepest_edge(core, hull, kind);
    if (best_edge.edge >= 0 && best_edge.separation > best_face.separation + 0.02f * core.radius) {
      const u8(&corners)[2] = hull.edge_vertices[best_edge.edge];
      const Vec3 start = hull.vertex(corners[0]);
      const Vec3 end = hull.vertex(corners[1]);
      const SegmentPoints closest = closest_points({core.first(), core.last() - core.first()}, {start, end - start});
      LocalManifold manifold;
      manifold.set_point(-best_edge.axis, closest.on_a - best_edge.axis * core.radius, closest.on_b, edge_id);
      return manifold;
    }
  }

  LocalManifold manifold = collide_core_hull_face(core, hull, best_face.face, margin);
  if (manifold.count > 0) {
    return manifold;
  }

  const Vec3 normal = hull.normal(best_face.face);
  const Vec3 deepest = dot(normal, core.first()) < dot(normal, core.last()) ? core.first() : core.last();
  const f32 height = dot(normal, deepest) - hull.offset(best_face.face);
  manifold.set_point(-normal, deepest - normal * core.radius, deepest - normal * height, deepest_point_id);
  return manifold;
}

} // namespace

LocalManifold collide_core_face(const RoundCore &core, const Face &face, f32 margin)
{
  Vec3 ends[2] = {core.first(), core.last()};
  if (core.count == 2 && !clip_to_face(face, ends[0], ends[1])) {
    return {};
  }

  const Vec3 normal = face.normal;
  const bool has_two_ends = core.count == 2 && length_squared(ends[1] - ends[0]) > 1e-4f * core.radius * core.radius;
  if (!has_two_ends && dot(normal, ends[1]) < dot(normal, ends[0])) {
    ends[0] = ends[1];
  }

  const f32 offset = dot(normal, face.corners[0]);
  LocalPoint points[2];
  i32 count = 0;
  for (i32 i = 0; i < (has_two_ends ? 2 : 1); i++) {
    const f32 separation = dot(normal, ends[i]) - offset - core.radius;
    if (separation <= margin) {
      const Vec3 middle = ends[i] - normal * (core.radius + separation * 0.5f);
      points[count++] = {middle, separation, i == 0 ? first_end_id : second_end_id};
    }
  }
  LocalManifold manifold;
  manifold.normal = -normal;
  manifold.set_points(points, count);
  return manifold;
}

LocalManifold touch_core(const RoundCore &core, const CoreContact &contact)
{
  LocalManifold manifold;
  manifold
    .set_point(contact.normal, contact.on_core + contact.normal * core.radius, contact.on_other, closest_point_id);
  return manifold;
}

LocalManifold collide_round_hull(
  const RoundCore &core,
  const HullView &hull,
  const PointCloud &cloud,
  HullKind kind,
  f32 margin)
{
  PointCloud core_cloud;
  core_cloud.set_points(core.points, core.count, core.radius);
  const GjkResult closest = gjk(core_cloud, cloud, {});
  if (closest.distance > core.radius + margin) {
    return {};
  }
  if (closest.distance > deep_core_distance * core.radius) {
    return collide_near_core(core, hull, closest, margin);
  }
  return collide_deep_core(core, hull, kind, margin);
}

LocalManifold collide_capsule_box(const RoundCore &capsule, Vec3 half_extents, f32 margin)
{
  const SegmentBoxDistance closest = segment_box_distance(capsule.first(), capsule.last(), half_extents);
  const f32 reach = capsule.radius + margin;
  if (closest.squared_distance > reach * reach) {
    return {};
  }

  const f32 distance = std::sqrt(closest.squared_distance);
  if (distance <= deep_core_distance * capsule.radius) {
    SmallHull box;
    box.set_box(half_extents);
    return collide_deep_core(capsule, box.view(), HullKind::solid, margin);
  }

  const Vec3 normal = (closest.on_box - closest.on_segment) * (1 / distance);
  for (i32 axis = 0; axis < 3; axis++) {
    if (std::fabs(normal[axis]) <= cos_face_contact) {
      continue;
    }

    // It lies flat on a face.
    const f32 side = normal[axis] < 0 ? 1.0f : -1.0f;
    const i32 u = (axis + 1) % 3;
    const i32 v = (axis + 2) % 3;
    Vec3 corners[4];
    for (i32 i = 0; i < 4; i++) {
      corners[i][axis] = side * half_extents[axis];
      corners[i][u] = i == 1 || i == 2 ? half_extents[u] : -half_extents[u];
      corners[i][v] = (i >= 2 ? side : -side) * half_extents[v];
    }
    Vec3 face_normal{};
    face_normal[axis] = side;
    const LocalManifold manifold = collide_core_face(capsule, {face_normal, corners}, margin);
    if (manifold.count > 0) {
      return manifold;
    }
  }
  return touch_core(capsule, {closest.on_segment, closest.on_box, normal});
}

} // namespace tumble
