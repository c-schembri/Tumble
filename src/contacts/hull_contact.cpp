#include "contacts/hull_contact.hpp"
#include "contacts/axis_bias.hpp"
#include "core/scratch.hpp"
#include "geometry/primitives.hpp"
#include <bit>

namespace tumble {
namespace {

constexpr i32 face_limit = 2 * Shape::max_hull_vertices;
constexpr i32 edge_limit = 3 * Shape::max_hull_vertices;
constexpr i32 clip_limit = 2 * Shape::max_hull_vertices + 8;

} // namespace

void MovedHull::set(const HullView &hull, const Transform &pose)
{
  const Mat3 rotation = to_mat3(pose.rotation);
  Vec3x8 rows[3];
  Float8 offset[3];
  for (i32 axis = 0; axis < 3; axis++) {
    rows[axis] = Vec3x8(Vec3{rotation.c0[axis], rotation.c1[axis], rotation.c2[axis]});
    offset[axis] = Float8(pose.position[axis]);
  }

  for (i32 i = 0; i < hull.vertex_count; i += 8) {
    const Vec3x8 vertices = hull.vertices_at(i);
    for (i32 axis = 0; axis < 3; axis++) {
      (dot(rows[axis], vertices) + offset[axis]).store(vertices_[axis] + i);
    }
  }

  for (i32 i = 0; i < hull.face_count; i += 8) {
    const Vec3x8 normals = hull.normals_at(i);
    Float8 plane_offset = hull.offsets_at(i);
    for (i32 axis = 0; axis < 3; axis++) {
      const Float8 rotated = dot(rows[axis], normals);
      rotated.store(planes_[axis] + i);
      plane_offset = madd(rotated, offset[axis], plane_offset);
    }
    plane_offset.store(planes_[3] + i);
  }

  for (i32 i = 0; i < hull.edge_count; i += 8) {
    for (i32 column = 0; column < edge_columns; column += 3) {
      const Vec3x8 vectors = hull.edge_vectors(column, i);
      for (i32 axis = 0; axis < 3; axis++) {
        Float8 rotated = dot(rows[axis], vectors);
        if (column == edge_point) {
          rotated = rotated + offset[axis];
        }
        rotated.store(edges_[column + axis] + i);
      }
    }
  }

  view_ = hull;
  for (i32 i = 0; i < 3; i++) {
    view_.vertices[i] = vertices_[i];
  }
  for (i32 i = 0; i < 4; i++) {
    view_.planes[i] = planes_[i];
  }
  for (i32 i = 0; i < edge_columns; i++) {
    view_.edges[i] = edges_[i];
  }
  view_.center = pose * hull.center;
}

f32 lowest_along(const HullView &hull, Vec3 direction)
{
  const Vec3x8 directions(direction);
  Float8 lowest(FLT_MAX);
  for (i32 i = 0; i < hull.vertex_count; i += 8) {
    lowest = min(lowest, dot(hull.vertices_at(i), directions));
  }
  alignas(32) f32 lanes[8];
  lowest.store(lanes);
  return *std::min_element(lanes, lanes + 8);
}

FaceAxis find_face_axis(const HullView &a, const HullView &b, f32 limit)
{
  // The ball inside B bounds every separation from above, so only the few faces that look at B need their exact value.
  alignas(32) f32 bounds[face_limit + 8];
  const Vec3x8 center(b.center);
  const Float8 inner_radius(b.inner_radius);
  for (i32 i = 0; i < a.face_count; i += 8) {
    (dot(a.normals_at(i), center) - a.offsets_at(i) - inner_radius).store(bounds + i);
  }

  const auto separation_of = [&](i32 face) {
    return lowest_along(b, a.normal(face)) - a.offset(face);
  };
  const i32 most_promising = i32(std::max_element(bounds, bounds + a.face_count) - bounds);
  FaceAxis best{most_promising, separation_of(most_promising)};
  for (i32 face = 0; face < a.face_count && best.separation <= limit; face++) {
    if (bounds[face] <= best.separation || face == most_promising) {
      continue;
    }

    const f32 separation = separation_of(face);
    if (separation > best.separation) {
      best = {face, separation};
    }
  }
  return best;
}

namespace {

// Collects the edges of `hull` that could carry an axis with at least a `minimum` separation from the other polyhedron.
i32 find_facing_edges(const HullView &hull, const HullView &other, f32 minimum, u16 *edges)
{
  // An axis between the normals n1 and n2 of the faces at an edge separates by at most dot(axis, q - p) for an edge
  // point p and the centre q of a ball inside the other body, less the radius of the ball.
  const Float8 zero = Float8::zero();
  const Float8 one(1.0f);
  const Float8 required(minimum + other.inner_radius);
  i32 count = 0;
  for (i32 i = 0; i < hull.edge_count; i += 8) {
    const Vec3x8 points = hull.edge_vectors(edge_point, i);
    const Vec3x8 first_normals = hull.edge_vectors(edge_first_normal, i);
    const Vec3x8 second_normals = hull.edge_vectors(edge_second_normal, i);
    const Float8 widest = sqrt(Float8(2.0f) / max(one + dot(first_normals, second_normals), Float8(1e-6f)));
    const Vec3x8 offset = Vec3x8(other.center) - points;
    const Float8 larger = max(dot(first_normals, offset), dot(second_normals, offset));
    const Float8 kept = select(larger > zero, larger * widest, larger) >= required;
    for (u32 lanes = u32(move_mask(kept)); lanes != 0; lanes &= lanes - 1) {
      const i32 edge = i + std::countr_zero(lanes);
      if (edge < hull.edge_count) {
        edges[count++] = u16(edge);
      }
    }
  }
  return count;
}

} // namespace

EdgePairAxis find_edge_axis(const HullView &a, const HullView &b, f32 minimum, f32 limit)
{
  EdgePairAxis best;
  best.separation = minimum;
  u16 facing_a[edge_limit];
  u16 facing_b[edge_limit];
  const i32 count_a = find_facing_edges(a, b, minimum, facing_a);
  const i32 count_b = count_a > 0 ? find_facing_edges(b, a, minimum, facing_b) : 0;
  if (count_b == 0) {
    return best;
  }

  // Pack the edges of B that are left and pad them with copies of the first.
  alignas(32) f32 packed_b[edge_columns][edge_limit + 8];
  for (i32 column = 0; column < edge_columns; column++) {
    for (i32 j = 0; j < count_b; j++) {
      packed_b[column][j] = b.edges[column][facing_b[j]];
    }
    for (i32 j = count_b; j < pad8(count_b); j++) {
      packed_b[column][j] = b.edges[column][facing_b[0]];
    }
  }

  const Float8 zero = Float8::zero();
  Float8 best_separation(minimum);
  for (i32 i = 0; i < count_a; i++) {
    const i32 edge_a = facing_a[i];
    const Vec3x8 point_a(a.edge_vector(edge_point, edge_a));
    const Vec3x8 direction_a(a.edge_vector(edge_direction, edge_a));
    const Vec3x8 normal_a1(a.edge_vector(edge_first_normal, edge_a));
    const Vec3x8 normal_a2(a.edge_vector(edge_second_normal, edge_a));
    const Float8 squared_length_a = dot(direction_a, direction_a);
    for (i32 j = 0; j < count_b; j += 8) {
      const auto vectors_b = [&](i32 column) {
        return Vec3x8(
          Float8::load(packed_b[column] + j),
          Float8::load(packed_b[column + 1] + j),
          Float8::load(packed_b[column + 2] + j));
      };
      const Vec3x8 direction_b = vectors_b(edge_direction);
      const Vec3x8 normal_b1 = vectors_b(edge_first_normal);
      const Vec3x8 normal_b2 = vectors_b(edge_second_normal);

      // Two edges touch only where the arcs (a1, a2) and (-b1, -b2) between their face normals cross.
      const Float8 b1_side = -dot(normal_b1, direction_a);
      const Float8 b2_side = -dot(normal_b2, direction_a);
      const Float8 a1_side = dot(normal_a1, direction_b);
      const Float8 a2_side = dot(normal_a2, direction_b);
      const Float8 b_spans_a = b1_side * b2_side < zero;
      const Float8 a_spans_b = a1_side * a2_side < zero;
      const Float8 same_hemisphere = b1_side * a2_side > zero;
      const Float8 arcs_cross = b_spans_a & a_spans_b & same_hemisphere;
      if (move_mask(arcs_cross) == 0) {
        continue;
      }

      const Vec3x8 unnormalized = cross(direction_a, direction_b);
      const Float8 squared_length = dot(unnormalized, unnormalized);
      const Float8 smallest_length = Float8(1e-4f) * squared_length_a * dot(direction_b, direction_b);
      const Float8 is_usable = arcs_cross & (squared_length > smallest_length);
      if (move_mask(is_usable) == 0) {
        continue;
      }

      // Point the axis out of A, where it lies between the two face normals.
      const Vec3x8 axis = unnormalized * (Float8(1.0f) / sqrt(squared_length));
      const Float8 points_into_a = dot(axis, normal_a1 + normal_a2) < zero;
      const Vec3x8 normal = select(points_into_a, {-axis.x, -axis.y, -axis.z}, axis);
      const Float8 distance = dot(normal, vectors_b(edge_point) - point_a);
      const Float8 separation = select(is_usable, distance, Float8(-FLT_MAX));
      u32 better = u32(move_mask(separation > best_separation));
      if (better == 0) {
        continue;
      }

      alignas(32) f32 separations[8];
      alignas(32) f32 normals[3][8];
      separation.store(separations);
      normal.x.store(normals[0]);
      normal.y.store(normals[1]);
      normal.z.store(normals[2]);
      for (; better != 0; better &= better - 1) {
        const i32 lane = std::countr_zero(better);
        const bool is_padding = j + lane >= count_b;
        if (!is_padding && separations[lane] > best.separation) {
          best.separation = separations[lane];
          best.edge_a = edge_a;
          best.edge_b = facing_b[j + lane];
          best.normal = {normals[0][lane], normals[1][lane], normals[2][lane]};
        }
      }
      best_separation = Float8(best.separation);
      if (best.separation > limit) {
        return best;
      }
    }
  }
  return best;
}

namespace {

Segment edge_segment(const HullView &hull, i32 edge)
{
  const Vec3 start = hull.vertex(hull.edge_vertices[edge][0]);
  const Vec3 end = hull.vertex(hull.edge_vertices[edge][1]);
  return {start, end - start};
}

LocalManifold edge_contact(const HullView &a, const Segment &edge_b, const EdgePairAxis &axis)
{
  const SegmentPoints closest = closest_points(edge_segment(a, axis.edge_a), edge_b);
  const u32 id = 0x20000u + u32(axis.edge_a) * 1024u + u32(axis.edge_b);
  LocalManifold manifold;
  manifold.set_point(axis.normal, closest.on_a, closest.on_b, id);
  return manifold;
}

} // namespace

LocalManifold edge_contact(const HullView &a, const HullView &b, const EdgePairAxis &axis)
{
  return edge_contact(a, edge_segment(b, axis.edge_b), axis);
}

namespace {

struct ClipPoint {
  Vec3 position;
  u32 id;
};

i32 find_incident_face(const HullView &hull, Vec3 reference_normal)
{
  alignas(32) f32 alignment[face_limit + 8];
  const Vec3x8 normal(reference_normal);
  for (i32 i = 0; i < hull.face_count; i += 8) {
    dot(hull.normals_at(i), normal).store(alignment + i);
  }
  return i32(std::min_element(alignment, alignment + hull.face_count) - alignment);
}

// Copies the part of a polygon on the inner side of a plane to `result` and returns its point count.
i32 clip_polygon(
  const ClipPoint *points,
  i32 count,
  Vec3 plane_normal,
  f32 plane_offset,
  u32 plane_id,
  ClipPoint *result)
{
  i32 result_count = 0;
  ClipPoint previous = points[count - 1];
  f32 previous_distance = dot(plane_normal, previous.position) - plane_offset;
  for (i32 i = 0; i < count; i++) {
    const ClipPoint point = points[i];
    const f32 distance = dot(plane_normal, point.position) - plane_offset;
    const bool crosses_plane = (previous_distance <= 0) != (distance <= 0);
    if (crosses_plane) {
      const f32 t = previous_distance / (previous_distance - distance);
      const u32 id = mix_ids(plane_id, std::min(previous.id, point.id), std::max(previous.id, point.id));
      result[result_count++] = {lerp(previous.position, point.position, t), id};
    }
    if (distance <= 0) {
      result[result_count++] = point;
    }
    previous = point;
    previous_distance = distance;
  }
  return result_count;
}

} // namespace

namespace {

using ClipBuffer = Scratch<ClipPoint, clip_limit>;

// Visits the corners of a face in order.
template <class Visit>
void for_each_corner(const HullView &hull, i32 face, Visit &&visit)
{
  for (i32 i = hull.face_start[face]; i < hull.face_start[face + 1]; i++) {
    visit(hull.vertex(hull.face_vertices[i]), u32(hull.face_vertices[i]));
  }
}

template <class Visit>
void for_each_corner(const TriangleFace &triangle, i32, Visit &&visit)
{
  for (i32 i = 0; i < 3; i++) {
    visit(triangle.corners[i], u32(i));
  }
}

struct ReferencePlane {
  Vec3 normal;
  f32 offset;
  Reference role;
};

template <class ReferenceShape, class IncidentShape>
LocalManifold clip_faces(
  const ReferencePlane &plane,
  const ReferenceShape &reference,
  i32 reference_face,
  const IncidentShape &incident,
  i32 incident_face,
  f32 margin)
{
  const u32 first_id = plane.role == Reference::a ? 0u : 0x10000u;
  ClipBuffer buffers[2];
  ClipPoint *polygon = buffers[0].data();
  ClipPoint *clipped = buffers[1].data();
  i32 count = 0;
  for_each_corner(incident, incident_face, [&](Vec3 corner, u32 id) {
    polygon[count++] = {corner, first_id + id};
  });

  Vec3 first_corner;
  Vec3 corner;
  i32 side = 0;
  const auto clip_side = [&](Vec3 from, Vec3 to, u32 id) {
    if (count == 0) {
      return;
    }
    const Vec3 outward = cross(to - from, plane.normal);
    count = clip_polygon(polygon, count, outward, dot(outward, from), first_id + id, clipped);
    std::swap(polygon, clipped);
  };
  for_each_corner(reference, reference_face, [&](Vec3 next_corner, u32) {
    if (side == 0) {
      first_corner = next_corner;
    } else {
      clip_side(corner, next_corner, u32(side));
    }
    corner = next_corner;
    side++;
  });
  clip_side(corner, first_corner, 0);

  Scratch<LocalPoint, clip_limit> points;
  i32 point_count = 0;
  for (i32 i = 0; i < count; i++) {
    const f32 separation = dot(plane.normal, polygon[i].position) - plane.offset;
    if (separation <= margin) {
      points[point_count++] = {polygon[i].position - plane.normal * (separation * 0.5f), separation, polygon[i].id};
    }
  }
  LocalManifold manifold;
  manifold.normal = plane.role == Reference::a ? plane.normal : -plane.normal;
  manifold.set_points(points.data(), point_count);
  return manifold;
}

} // namespace

LocalManifold face_contact(const HullView &reference, i32 face, const HullView &incident, Reference role, f32 margin)
{
  const ReferencePlane plane{reference.normal(face), reference.offset(face), role};
  return clip_faces(plane, reference, face, incident, find_incident_face(incident, plane.normal), margin);
}

LocalManifold face_contact(const HullView &hull, i32 face, const TriangleFace &incident, f32 margin)
{
  const ReferencePlane plane{hull.normal(face), hull.offset(face), Reference::a};
  return clip_faces(plane, hull, face, incident, 0, margin);
}

LocalManifold face_contact(const TriangleFace &reference, const HullView &incident, f32 margin)
{
  const ReferencePlane plane{reference.normal, dot(reference.normal, reference.corners[0]), Reference::b};
  return clip_faces(plane, reference, 0, incident, find_incident_face(incident, plane.normal), margin);
}

FaceAxis find_face_axis(const HullView &hull, const TriangleFace &triangle, f32 limit)
{
  const Vec3x8 corners[3] = {triangle.corners[0], triangle.corners[1], triangle.corners[2]};
  FaceAxis best{0, -FLT_MAX};
  Float8 best_separation(-FLT_MAX);
  for (i32 i = 0; i < hull.face_count; i += 8) {
    const Vec3x8 normals = hull.normals_at(i);
    const Float8 lowest = min(dot(normals, corners[0]), min(dot(normals, corners[1]), dot(normals, corners[2])));
    const Float8 separation = lowest - hull.offsets_at(i);
    u32 better = u32(move_mask(separation > best_separation));
    if (better == 0) {
      continue;
    }

    alignas(32) f32 separations[8];
    separation.store(separations);
    for (; better != 0; better &= better - 1) {
      const i32 lane = std::countr_zero(better);
      if (separations[lane] > best.separation) {
        best = {i + lane, separations[lane]};
      }
    }
    if (best.separation > limit) {
      return best;
    }
    best_separation = Float8(best.separation);
  }
  return best;
}

EdgePairAxis find_edge_axis(const HullView &hull, const TriangleFace &triangle, u32 edges, f32 minimum, f32 limit)
{
  EdgePairAxis best;
  best.separation = minimum;
  const Float8 zero = Float8::zero();
  const Vec3x8 triangle_normal(triangle.normal);
  for (i32 edge = 0; edge < 3; edge++) {
    if ((edges >> edge & 1) == 0) {
      continue;
    }

    const Vec3 corner = triangle.corners[edge];
    const Vec3 to_next = triangle.corners[edge == 2 ? 0 : edge + 1] - corner;
    const Vec3x8 corners(corner);
    const Vec3x8 direction(to_next);
    const Float8 squared_length = dot(direction, direction);
    for (i32 i = 0; i < hull.edge_count; i += 8) {
      // See above. The normals on both sides of the triangle edge are opposite, so their arc is the half circle through
      // the direction out of the triangle.
      const Vec3x8 first_normal = hull.edge_vectors(edge_first_normal, i);
      const Vec3x8 second_normal = hull.edge_vectors(edge_second_normal, i);
      const Float8 first_side = dot(first_normal, direction);
      const Float8 second_side = dot(second_normal, direction);
      const Float8 may_touch = first_side * second_side < zero;
      if (move_mask(may_touch) == 0) {
        continue;
      }

      // Only axes out of the hull that lean away from the front of the triangle count.
      const Vec3x8 hull_direction = hull.edge_vectors(edge_direction, i);
      const Vec3x8 unnormalized = cross(hull_direction, direction);
      const Float8 points_into_hull = dot(unnormalized, first_normal + second_normal) < zero;
      const Vec3x8 outward = select(
        points_into_hull,
        {-unnormalized.x, -unnormalized.y, -unnormalized.z},
        unnormalized);
      const Float8 squared = dot(outward, outward);
      const Float8 smallest = Float8(1e-4f) * squared_length * dot(hull_direction, hull_direction);
      const Float8 is_usable = may_touch & (squared > smallest) & (dot(outward, triangle_normal) < zero);
      const Float8 distance = dot(outward, corners - hull.edge_vectors(edge_point, i)) / sqrt(squared);
      u32 better = u32(move_mask(is_usable & (distance > Float8(best.separation))));
      if (better == 0) {
        continue;
      }

      alignas(32) f32 separations[8];
      alignas(32) f32 normals[3][8];
      const Vec3x8 normal = outward * (Float8(1.0f) / sqrt(squared));
      distance.store(separations);
      normal.x.store(normals[0]);
      normal.y.store(normals[1]);
      normal.z.store(normals[2]);
      for (; better != 0; better &= better - 1) {
        const i32 lane = std::countr_zero(better);
        const Vec3 axis{normals[0][lane], normals[1][lane], normals[2][lane]};
        // The hull has to be on the outer side of the edge.
        const bool is_outside = dot(cross(to_next, triangle.normal), axis) < 0;
        if (i + lane < hull.edge_count && is_outside && separations[lane] > best.separation) {
          best = {separations[lane], i + lane, edge, axis};
        }
      }
      if (best.separation > limit) {
        return best;
      }
    }
  }
  return best;
}

LocalManifold edge_contact(const HullView &hull, const TriangleFace &triangle, const EdgePairAxis &axis)
{
  const Vec3 start = triangle.corners[axis.edge_b];
  const Vec3 end = triangle.corners[axis.edge_b == 2 ? 0 : axis.edge_b + 1];
  return edge_contact(hull, {start, end - start}, axis);
}

namespace {

bool is_still_separated(const HullView &a, const HullView &b, f32 margin, const SeparatingAxis &axis)
{
  switch (axis.kind) {
  case SeparatingAxis::Kind::none:
    return false;
  case SeparatingAxis::Kind::face_of_a:
    return axis.a < a.face_count && lowest_along(b, a.normal(axis.a)) - a.offset(axis.a) > margin;
  case SeparatingAxis::Kind::face_of_b:
    return axis.b < b.face_count && lowest_along(a, b.normal(axis.b)) - b.offset(axis.b) > margin;
  case SeparatingAxis::Kind::edges:
    break;
  }

  if (axis.a >= a.edge_count || axis.b >= b.edge_count) {
    return false;
  }
  const Vec3 direction_a = a.edge_vector(edge_direction, axis.a);
  const Vec3 direction_b = b.edge_vector(edge_direction, axis.b);
  Vec3 normal = normalize(cross(direction_a, direction_b));
  if (dot(normal, b.center - a.center) < 0) {
    normal = -normal;
  }
  return lowest_along(b, normal) + lowest_along(a, -normal) > margin;
}

} // namespace

LocalManifold collide_hulls(const HullView &a, const HullView &b, f32 margin, SeparatingAxis &last_axis)
{
  if (is_still_separated(a, b, margin, last_axis)) {
    return {};
  }

  using Kind = SeparatingAxis::Kind;
  last_axis.kind = Kind::none;
  const FaceAxis face_a = find_face_axis(a, b, margin);
  if (face_a.separation > margin) {
    last_axis = {Kind::face_of_a, u16(face_a.face), 0};
    return {};
  }

  const FaceAxis face_b = find_face_axis(b, a, margin);
  if (face_b.separation > margin) {
    last_axis = {Kind::face_of_b, 0, u16(face_b.face)};
    return {};
  }

  const bool use_b = face_b.separation > face_a.separation + face_bias * margin;
  const f32 face_separation = use_b ? face_b.separation : face_a.separation;
  const f32 minimum = std::min(edge_threshold(face_separation, margin), margin);
  const EdgePairAxis edges = find_edge_axis(a, b, minimum, margin);
  if (edges.found()) {
    if (edges.separation > margin) {
      last_axis = {Kind::edges, u16(edges.edge_a), u16(edges.edge_b)};
      return {};
    }
    return edge_contact(a, b, edges);
  }

  const LocalManifold manifold = use_b ? face_contact(b, face_b.face, a, Reference::b, margin)
                                       : face_contact(a, face_a.face, b, Reference::a, margin);
  if (manifold.count > 0) {
    return manifold;
  }

  const EdgePairAxis any_edges = find_edge_axis(a, b, -FLT_MAX, margin);
  return any_edges.found() ? edge_contact(a, b, any_edges) : LocalManifold{};
}

} // namespace tumble
