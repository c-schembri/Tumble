#include "contacts/triangle_batch.hpp"
#include "geometry/wide_segments.hpp"
#include <cmath>

namespace tumble {
namespace {

TUMBLE_INLINE Vec3x8 load(const f32 (&source)[3][8])
{
  return {Float8::load(source[0]), Float8::load(source[1]), Float8::load(source[2])};
}

TUMBLE_INLINE void store(const Vec3x8 &vectors, f32 (&target)[3][8])
{
  vectors.x.store(target[0]);
  vectors.y.store(target[1]);
  vectors.z.store(target[2]);
}

struct Triangles {
  Vec3x8 corners[3];
  // From each corner to the next.
  Vec3x8 edges[3];
  // Point inward along the triangle, at a right angle to each edge.
  Vec3x8 inward[3];
  Vec3x8 normal;

  TUMBLE_INLINE explicit Triangles(const TriangleBatch &batch)
  {
    for (i32 k = 0; k < 3; k++) {
      corners[k] = load(batch.corners[k]);
    }
    for (i32 k = 0; k < 3; k++) {
      edges[k] = corners[k == 2 ? 0 : k + 1] - corners[k];
    }
    const Vec3x8 unnormalized = cross(edges[0], corners[2] - corners[0]);
    normal = unnormalized * (Float8(1.0f) / sqrt(dot(unnormalized, unnormalized)));
    for (i32 k = 0; k < 3; k++) {
      inward[k] = cross(normal, edges[k]);
    }
  }

  /// Whether points lie within the sides of the triangles, at any height.
  TUMBLE_INLINE Float8 contain(const Vec3x8 &points) const
  {
    const Float8 zero = Float8::zero();
    return (dot(inward[0], points - corners[0]) >= zero) & (dot(inward[1], points - corners[1]) >= zero) &
      (dot(inward[2], points - corners[2]) >= zero);
  }
};

} // namespace

void find_core_distances(const RoundCore &core, const TriangleBatch &batch, f32 reach, CoreDistances &result)
{
  const Triangles triangles(batch);
  const Float8 zero = Float8::zero();
  const Float8 farthest(reach);
  const Vec3x8 first(core.first());
  const Vec3x8 last(core.last());
  const Float8 first_height = dot(triangles.normal, first - triangles.corners[0]);
  const Float8 last_height = dot(triangles.normal, last - triangles.corners[0]);
  const Float8 is_in_front = first_height + last_height >= zero;
  const Float8 may_touch = is_in_front & (min(first_height, last_height) <= farthest);
  const u32 used_lanes = (1u << batch.count) - 1;
  result.lanes = u32(move_mask(may_touch)) & used_lanes;
  if (result.lanes == 0) {
    return;
  }

  ClosestPoints8 closest;
  closest.add(first, nmadd(triangles.normal, first_height, first), triangles.contain(first));
  if (core.count == 1) {
    for (i32 k = 0; k < 3; k++) {
      closest.add_point_segment(first, triangles.corners[k], triangles.edges[k]);
    }
  } else {
    closest.add(last, nmadd(triangles.normal, last_height, last), triangles.contain(last));
    const Vec3x8 axis = last - first;
    for (i32 k = 0; k < 3; k++) {
      closest.add_segments(first, axis, triangles.corners[k], triangles.edges[k]);
    }

    const Vec3x8 crossing = madd(axis, first_height / (first_height - last_height), first);
    const Float8 passes_through = (first_height * last_height < zero) & triangles.contain(crossing);
    closest.squared_distance = select(passes_through, zero, closest.squared_distance);
    closest.on_a = select(passes_through, crossing, closest.on_a);
    closest.on_b = select(passes_through, crossing, closest.on_b);
  }

  const Float8 distance = sqrt(closest.squared_distance);
  result.lanes &= u32(move_mask(distance <= farthest));
  distance.store(result.distance);
  store(closest.on_a, result.on_core);
  store(closest.on_b, result.on_triangle);
  store(triangles.normal, result.triangle_normal);
}

namespace {

// The first hit on each triangle, collected from its face, edges and corners.
struct FirstHit {
  Float8 fraction;
  Vec3x8 point;
  Float8 found = Float8::zero() < Float8::zero();

  TUMBLE_INLINE void add(Float8 hit_fraction, const Vec3x8 &hit_point, Float8 is_valid)
  {
    const Float8 is_first = is_valid & (hit_fraction < fraction);
    fraction = select(is_first, hit_fraction, fraction);
    point = select(is_first, hit_point, point);
    found = found | is_first;
  }
};

// Solves |offset + t * motion| = radius for the smaller t. Gives 0 when that is in the past.
TUMBLE_INLINE Float8 first_touch(const Vec3x8 &offset, const Vec3x8 &motion, Float8 squared_radius, Float8 &is_valid)
{
  const Float8 zero = Float8::zero();
  const Float8 a = dot(motion, motion);
  const Float8 b = dot(offset, motion);
  const Float8 c = dot(offset, offset) - squared_radius;
  const Float8 discriminant = msub(b, b, a * c);
  is_valid = (b < zero) & (discriminant >= zero) & (a > zero);
  return max((-b - sqrt(max(discriminant, zero))) / max(a, Float8(FLT_MIN)), zero);
}

} // namespace

void sweep_sphere(
  Vec3 center,
  f32 radius,
  Vec3 motion,
  f32 max_fraction,
  const TriangleBatch &batch,
  SphereHits &result)
{
  const Triangles triangles(batch);
  const Float8 zero = Float8::zero();
  const Vec3x8 start(center);
  const Vec3x8 motions(motion);
  const Float8 height = dot(triangles.normal, start - triangles.corners[0]);
  const Float8 climb = dot(triangles.normal, motions);
  const Float8 reaches_plane = height + climb * Float8(max_fraction) <= Float8(radius);
  const Float8 may_touch = (height >= zero) & (climb < zero) & reaches_plane;
  result.lanes = u32(move_mask(may_touch)) & ((1u << batch.count) - 1);
  if (result.lanes == 0) {
    return;
  }

  // Just above the limit, so that hits exactly at it count.
  FirstHit hit{Float8(std::nextafter(max_fraction, FLT_MAX)), Vec3x8::zero()};
  const Float8 face_fraction = max((Float8(radius) - height) / climb, zero);
  const Vec3x8 touching_center = madd(motions, face_fraction, start);
  const Vec3x8 on_face = nmadd(
    triangles.normal,
    dot(triangles.normal, touching_center - triangles.corners[0]),
    touching_center);
  hit.add(face_fraction, on_face, triangles.contain(on_face));

  const Float8 squared_radius(radius * radius);
  for (i32 k = 0; k < 3; k++) {
    const Vec3x8 offset = start - triangles.corners[k];
    Float8 is_valid;
    const Float8 corner_fraction = first_touch(offset, motions, squared_radius, is_valid);
    hit.add(corner_fraction, triangles.corners[k], is_valid);

    // The same with everything along the edge taken out.
    const Vec3x8 &edge = triangles.edges[k];
    const Float8 inverse = Float8(1.0f) / dot(edge, edge);
    const Float8 start_along = dot(offset, edge) * inverse;
    const Float8 motion_along = dot(motions, edge) * inverse;
    const Vec3x8 offset_across = nmadd(edge, start_along, offset);
    const Vec3x8 motion_across = nmadd(edge, motion_along, motions);
    const Float8 edge_fraction = first_touch(offset_across, motion_across, squared_radius, is_valid);
    const Float8 along = madd(motion_along, edge_fraction, start_along);
    const Float8 is_on_edge = (along >= zero) & (along <= Float8(1.0f));
    hit.add(edge_fraction, madd(edge, along, triangles.corners[k]), is_valid & is_on_edge);
  }

  result.lanes &= u32(move_mask(hit.found));
  hit.fraction.store(result.fraction);
  store(hit.point, result.point);
  store(triangles.normal, result.triangle_normal);
}

u32 find_touched_triangles(
  const OrientedBox &box,
  Vec3 shape_center,
  const TriangleBatch &batch,
  f32 margin,
  f32 (&normals)[3][8])
{
  const Vec3x8 center(box.center);
  Vec3x8 corners[3];
  for (i32 k = 0; k < 3; k++) {
    corners[k] = load(batch.corners[k]) - center;
  }
  const Vec3x8 unnormalized = cross(corners[1] - corners[0], corners[2] - corners[0]);
  const Vec3x8 normal = unnormalized * (Float8(1.0f) / sqrt(dot(unnormalized, unnormalized)));
  store(normal, normals);

  // Separate along the normal first, then along the axes of the box.
  const Float8 height = -dot(normal, corners[0]);
  const Float8 center_height = height + dot(normal, Vec3x8(shape_center) - center);
  Float8 reach(margin);
  Float8 touches = center_height >= Float8::zero();
  for (i32 i = 0; i < 3; i++) {
    const Vec3x8 axis(box.axes[i]);
    const Float8 half_extent(box.half_extents[i]);
    reach = madd(abs(dot(normal, axis)), half_extent, reach);

    const Float8 a = dot(corners[0], axis);
    const Float8 b = dot(corners[1], axis);
    const Float8 c = dot(corners[2], axis);
    const Float8 limit = half_extent + Float8(margin);
    touches = touches & (min(a, min(b, c)) <= limit) & (max(a, max(b, c)) >= -limit);
  }
  touches = touches & (height <= reach);
  return u32(move_mask(touches)) & ((1u << batch.count) - 1);
}

} // namespace tumble
