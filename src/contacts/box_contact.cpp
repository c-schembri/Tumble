#include "contacts/box_contact.hpp"
#include "contacts/axis_bias.hpp"
#include "geometry/primitives.hpp"

namespace tumble {
namespace {

i32 next_axis(i32 axis)
{
  return axis == 2 ? 0 : axis + 1;
}

// Ties go to the later axis, except that y beats x.
i32 largest_axis(Vec3 v)
{
  const i32 larger = v.x > v.y ? 0 : 1;
  return v.z > v[larger] ? 2 : larger;
}

// Box B in the space of box A.
struct BoxPair {
  Vec3 half_a;
  Vec3 half_b;
  Mat3 rotation;
  Vec3 offset;
  // Magnitudes of the elements of `rotation`.
  Mat3 magnitude;
};

struct EdgeAxis {
  f32 separation = -FLT_MAX;
  i32 edge_a = 0;
  i32 edge_b = 0;
  // From A to B.
  Vec3 normal{};
};

// Finds the best of the nine cross products of edges. Returns false when one of them separates the boxes.
bool find_edge_axis(const BoxPair &boxes, f32 margin, EdgeAxis &best)
{
  const Mat3 &rotation = boxes.rotation;
  const Mat3 &magnitude = boxes.magnitude;
  for (i32 i = 0; i < 3; i++) {
    const i32 i1 = next_axis(i);
    const i32 i2 = next_axis(i1);
    for (i32 j = 0; j < 3; j++) {
      const i32 j1 = next_axis(j);
      const i32 j2 = next_axis(j1);
      // The cross product of axis i of A and axis j of B only has components on the other two axes of A.
      const f32 x = -rotation[j][i2];
      const f32 y = rotation[j][i1];
      const f32 squared_length = x * x + y * y;
      const bool is_parallel = squared_length < 1e-4f;
      if (is_parallel) {
        continue;
      }

      const f32 distance = boxes.offset[i1] * x + boxes.offset[i2] * y;
      const f32 reach = boxes.half_a[i1] * magnitude[j][i2] + boxes.half_a[i2] * magnitude[j][i1] +
        boxes.half_b[j1] * magnitude[j2][i] + boxes.half_b[j2] * magnitude[j1][i];
      const f32 inverse_length = 1 / std::sqrt(squared_length);
      const f32 separation = (std::fabs(distance) - reach) * inverse_length;
      if (separation > margin) {
        return false;
      }

      if (separation > best.separation) {
        const f32 scale = distance < 0 ? -inverse_length : inverse_length;
        best = {separation, i, j, {}};
        best.normal[i1] = x * scale;
        best.normal[i2] = y * scale;
      }
    }
  }
  return true;
}

LocalManifold edge_contact(const BoxPair &boxes, const EdgeAxis &axis)
{
  // Each box has four parallel edges. Take the one that faces the other box.
  const Vec3 normal_in_b = transpose_mul(boxes.rotation, axis.normal);
  Vec3 start_a{};
  Vec3 start_b{};
  for (i32 k = 0; k < 3; k++) {
    start_a[k] = axis.normal[k] > 0 ? boxes.half_a[k] : -boxes.half_a[k];
    start_b[k] = normal_in_b[k] > 0 ? -boxes.half_b[k] : boxes.half_b[k];
  }
  start_a[axis.edge_a] = -boxes.half_a[axis.edge_a];
  start_b[axis.edge_b] = -boxes.half_b[axis.edge_b];

  Segment edge_a{start_a, {}};
  edge_a.direction[axis.edge_a] = 2 * boxes.half_a[axis.edge_a];
  const Segment edge_b{
    boxes.rotation * start_b + boxes.offset,
    boxes.rotation[axis.edge_b] * (2 * boxes.half_b[axis.edge_b])};
  const SegmentPoints closest = closest_points(edge_a, edge_b);

  u32 id = u32(axis.edge_a * 3 + axis.edge_b) + 100;
  for (i32 k = 0; k < 3; k++) {
    id = id * 4 + (start_a[k] > 0) * 2 + (start_b[k] > 0);
  }
  LocalManifold manifold;
  manifold.set_point(axis.normal, closest.on_a, closest.on_b, id);
  return manifold;
}

struct ClipPoint {
  // Coordinates along the reference face.
  f32 u;
  f32 v;
  // Distance from the reference face.
  f32 height;
  u32 id;
};

// Cutting a rectangle at four lines gives at most eight points. The rest is for rounding errors.
constexpr i32 clip_limit = 12;

struct ClipPolygon {
  ClipPoint points[clip_limit];
  i32 count = 0;
};

// Copies the part of `polygon` where sign * coordinate <= limit to `result`.
void clip(
  const ClipPolygon &polygon,
  ClipPolygon &result,
  f32 ClipPoint::*coordinate,
  f32 sign,
  f32 limit,
  u32 plane_id)
{
  result.count = 0;
  if (polygon.count == 0) {
    return;
  }

  const auto distance_of = [&](const ClipPoint &point) {
    return sign * (point.*coordinate) - limit;
  };
  ClipPoint previous = polygon.points[polygon.count - 1];
  f32 previous_distance = distance_of(previous);
  for (i32 i = 0; i < polygon.count; i++) {
    const ClipPoint point = polygon.points[i];
    const f32 distance = distance_of(point);
    const bool crosses_plane = (previous_distance <= 0) != (distance <= 0);
    if (crosses_plane) {
      const f32 t = previous_distance / (previous_distance - distance);
      result.points[result.count++] = {
        previous.u + (point.u - previous.u) * t,
        previous.v + (point.v - previous.v) * t,
        previous.height + (point.height - previous.height) * t,
        mix_ids(plane_id, std::min(previous.id, point.id), std::max(previous.id, point.id))};
    }
    if (distance <= 0) {
      result.points[result.count++] = point;
    }
    previous = point;
    previous_distance = distance;
  }
}

// Cuts the face of the other box that looks most at the reference face off at its sides. `face` is an axis of the
// reference box, which is B when `reference_is_b` is set.
LocalManifold face_contact(const BoxPair &boxes, i32 face, bool reference_is_b, f32 margin)
{
  // The other, incident box in the space of the reference box.
  const Mat3 &rotation = boxes.rotation;
  const Mat3 incident_rotation = reference_is_b ? transpose(rotation) : rotation;
  const Vec3 incident_center = reference_is_b ? -transpose_mul(rotation, boxes.offset) : boxes.offset;
  const Vec3 half = reference_is_b ? boxes.half_b : boxes.half_a;
  const Vec3 incident_half = reference_is_b ? boxes.half_a : boxes.half_b;

  const i32 u = next_axis(face);
  const i32 v = next_axis(u);
  const f32 side = incident_center[face] < 0 ? -1.0f : 1.0f;
  const Vec3 alignment{
    incident_rotation.c0[face] * side,
    incident_rotation.c1[face] * side,
    incident_rotation.c2[face] * side};
  const Vec3 alignment_size = abs(alignment);
  const i32 incident_xy = alignment_size.x > alignment_size.y ? 0 : 1;
  const i32 incident_face = alignment_size[incident_xy] > alignment_size.z ? incident_xy : 2;
  const f32 incident_side = alignment[incident_face] > 0 ? -1.0f : 1.0f;

  const i32 incident_u = next_axis(incident_face);
  const i32 incident_v = next_axis(incident_u);
  const Vec3 face_center = incident_center +
    incident_rotation[incident_face] * (incident_side * incident_half[incident_face]);
  const Vec3 edge_u = incident_rotation[incident_u] * incident_half[incident_u];
  const Vec3 edge_v = incident_rotation[incident_v] * incident_half[incident_v];

  constexpr f32 corner_signs[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
  const u32 first_id = u32((reference_is_b ? 64 : 0) + face * 16 + incident_face * 4);
  ClipPolygon polygon;
  for (i32 i = 0; i < 4; i++) {
    const Vec3 corner = face_center + edge_u * corner_signs[i][0] + edge_v * corner_signs[i][1];
    polygon.points[i] = {corner[u], corner[v], corner[face] * side - half[face], first_id + u32(i)};
  }
  polygon.count = 4;
  ClipPolygon other;
  clip(polygon, other, &ClipPoint::u, 1, half[u], 1);
  clip(other, polygon, &ClipPoint::u, -1, half[u], 2);
  clip(polygon, other, &ClipPoint::v, 1, half[v], 3);
  clip(other, polygon, &ClipPoint::v, -1, half[v], 4);

  LocalPoint points[clip_limit];
  i32 count = 0;
  for (i32 i = 0; i < polygon.count; i++) {
    const ClipPoint &clipped = polygon.points[i];
    if (clipped.height > margin) {
      continue;
    }

    Vec3 position{};
    position[u] = clipped.u;
    position[v] = clipped.v;
    position[face] = side * (half[face] + clipped.height * 0.5f);
    if (reference_is_b) {
      position = rotation * position + boxes.offset;
    }
    points[count++] = {position, clipped.height, clipped.id};
  }

  LocalManifold manifold;
  Vec3 normal{};
  normal[face] = side;
  manifold.normal = reference_is_b ? -(rotation * normal) : normal;
  manifold.set_points(points, count);
  return manifold;
}

} // namespace

bool boxes_overlap(Vec3 half_a, Vec3 half_b, const Transform &b_to_a)
{
  const Mat3 rotation = to_mat3(b_to_a.rotation);
  const Mat3 magnitude{abs(rotation.c0), abs(rotation.c1), abs(rotation.c2)};
  const Vec3 separations_a = abs(b_to_a.position) - half_a - magnitude * half_b;
  if (max_component(separations_a) > 0) {
    return false;
  }
  const Vec3 center_in_b = transpose_mul(rotation, b_to_a.position);
  const Vec3 separations_b = abs(center_in_b) - half_b - transpose_mul(magnitude, half_a);
  if (max_component(separations_b) > 0) {
    return false;
  }
  // The balls inside of the boxes often overlap already.
  const f32 inner_radii = min_component(half_a) + min_component(half_b);
  const bool is_deep = length_squared(b_to_a.position) < inner_radii * inner_radii;
  EdgeAxis unused;
  return is_deep || find_edge_axis({half_a, half_b, rotation, b_to_a.position, magnitude}, 0, unused);
}

LocalManifold collide_boxes(Vec3 half_a, Vec3 half_b, const Transform &b_to_a, f32 margin)
{
  const Mat3 rotation = to_mat3(b_to_a.rotation);
  const Mat3 magnitude{abs(rotation.c0), abs(rotation.c1), abs(rotation.c2)};
  const BoxPair boxes{half_a, half_b, rotation, b_to_a.position, magnitude};

  const Vec3 separations_a = abs(boxes.offset) - half_a - magnitude * half_b;
  const i32 face_a = largest_axis(separations_a);
  const f32 separation_a = separations_a[face_a];
  if (separation_a > margin) {
    return {};
  }

  const Vec3 separations_b = abs(transpose_mul(rotation, boxes.offset)) - half_b - transpose_mul(magnitude, half_a);
  const i32 face_b = largest_axis(separations_b);
  const f32 separation_b = separations_b[face_b];
  if (separation_b > margin) {
    return {};
  }

  EdgeAxis edge_axis;
  if (!find_edge_axis(boxes, margin, edge_axis)) {
    return {};
  }

  const bool use_b = separation_b > separation_a + face_bias * margin;
  if (edge_axis.separation > edge_threshold(use_b ? separation_b : separation_a, margin)) {
    return edge_contact(boxes, edge_axis);
  }
  return face_contact(boxes, use_b ? face_b : face_a, use_b, margin);
}

} // namespace tumble
