#include "contacts/box_contact.hpp"
#include "contacts/hull_contact.hpp"
#include "contacts/round_contact.hpp"
#include "geometry/small_hull.hpp"

namespace tumble {
namespace {

// Moves a manifold that was computed in the space of B to that of A.
LocalManifold moved(LocalManifold manifold, const Transform &b_to_a)
{
  manifold.normal = rotate(b_to_a.rotation, manifold.normal);
  for (i32 i = 0; i < manifold.count; i++) {
    manifold.points[i].position = b_to_a * manifold.points[i].position;
  }
  return manifold;
}

LocalManifold collide_round_polyhedron(const Shape &round, const Shape &polyhedron, const Transform &b_to_a, f32 margin)
{
  const Transform a_to_b{inverse_transform(b_to_a, {}), conjugate(b_to_a.rotation)};
  const bool is_box = polyhedron.type() == ShapeType::box;
  if (round.type() == ShapeType::sphere && is_box) {
    return collide_sphere_box(a_to_b.position, round.radius(), polyhedron.half_extents(), margin);
  }

  const RoundCore core(round, a_to_b);
  if (is_box) {
    return collide_capsule_box(core, polyhedron.half_extents(), margin);
  }
  const PointCloud cloud(polyhedron);
  return collide_round_hull(core, polyhedron.hull_data()->view(), cloud, HullKind::solid, margin);
}

} // namespace

LocalManifold collide_convex(
  const Shape &a,
  const Shape &b,
  const Transform &b_to_a,
  f32 margin,
  SeparatingAxis &last_axis)
{
  const bool b_is_round = b.type() <= ShapeType::capsule;
  if (a.type() == ShapeType::sphere && b_is_round) {
    return b.type() == ShapeType::sphere ? collide_spheres(b_to_a.position, a.radius(), b.radius(), margin)
                                         : collide_sphere_capsule(a, b, b_to_a, margin);
  }
  if (b_is_round) {
    return collide_capsules(a, b, b_to_a, margin);
  }

  if (a.type() <= ShapeType::capsule) {
    const LocalManifold manifold = collide_round_polyhedron(a, b, b_to_a, margin);
    return manifold.count > 0 ? moved(manifold, b_to_a) : manifold;
  }
  if (b.type() == ShapeType::box) {
    return collide_boxes(a.half_extents(), b.half_extents(), b_to_a, margin);
  }

  MovedHull hull_b;
  hull_b.set(b.hull_data()->view(), b_to_a);
  if (a.type() == ShapeType::box) {
    SmallHull box;
    box.set_box(a.half_extents());
    return collide_hulls(box.view(), hull_b.view(), margin, last_axis);
  }
  return collide_hulls(a.hull_data()->view(), hull_b.view(), margin, last_axis);
}

i32 collide(
  const Shape &a,
  const Transform &pose_a,
  const Shape &b,
  const Transform &pose_b,
  f32 margin,
  ContactManifold (&manifolds)[manifold_limit])
{
  detail::require(a.is_convex() || b.is_convex(), "collide() needs at least one convex shape");

  // The functions below want the simpler shape first.
  const bool is_swapped = a.type() > b.type();
  const Shape &first = is_swapped ? b : a;
  const Shape &second = is_swapped ? a : b;
  const Transform &first_pose = is_swapped ? pose_b : pose_a;
  const Transform &second_pose = is_swapped ? pose_a : pose_b;

  LocalManifold found[manifold_limit];
  i32 count = 0;
  Transform space = first_pose;
  if (second.is_convex()) {
    SeparatingAxis axis;
    found[0] = collide_convex(first, second, relative_to(first_pose, second_pose), margin, axis);
    count = found[0].count > 0 ? 1 : 0;
  } else {
    count = collide_surface(first, second, relative_to(second_pose, first_pose), margin, found);
    space = second_pose;
  }

  for (i32 i = 0; i < count; i++) {
    const LocalManifold &local = found[i];
    manifolds[i].normal = rotate(space.rotation, is_swapped ? -local.normal : local.normal);
    manifolds[i].point_count = local.count;
    for (i32 k = 0; k < local.count; k++) {
      manifolds[i].points[k] = {space * local.points[k].position, local.points[k].separation, 0};
    }
  }
  return count;
}

Array<ContactManifold> collide(
  const Shape &a,
  const Transform &pose_a,
  const Shape &b,
  const Transform &pose_b,
  f32 margin)
{
  ContactManifold manifolds[manifold_limit];
  const i32 count = collide(a, pose_a, b, pose_b, margin, manifolds);
  return {manifolds, manifolds + count};
}

} // namespace tumble
