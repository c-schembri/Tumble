#include "geometry/primitives.hpp"
#include "geometry/shape_cast.hpp"
#include "geometry/surface.hpp"
#include "world/world_impl.hpp"

namespace tumble {

bool WorldImpl::accepts(i32 index, const QueryFilter &filter) const
{
  const ColliderRecord &collider = colliders[index];
  const bool is_selected = collider.queryable && (collider.filter.category & filter.mask) != 0 &&
    (!collider.trigger || filter.include_triggers);
  const bool is_ignored = filter.ignore.is_valid() && filter.ignore == body_handle(collider.body);
  if (!is_selected || is_ignored) {
    return false;
  }
  return !filter.accept || filter.accept(collider_handle(index));
}

std::optional<RayHit> World::raycast(const Ray &ray, const QueryFilter &filter) const
{
  std::optional<RayHit> nearest;
  const auto visit = [&](i32 index, f32 limit) {
    const ColliderRecord &collider = impl_->colliders[index];
    const auto hit = collider.shape.raycast({ray.origin, ray.direction, limit}, collider.world_pose);
    // Of two hits at the same place, the collider with the lower index wins in any tree.
    const bool loses_tie = hit && nearest && hit->fraction == nearest->fraction &&
      u32(index) > nearest->collider.index();
    if (!hit || loses_tie || !impl_->accepts(index, filter)) {
      return limit;
    }
    nearest = RayHit{impl_->collider_handle(index), hit->point, hit->normal, hit->fraction, hit->triangle};
    return hit->fraction;
  };
  impl_->raycast_trees(ray.origin, ray.direction, {}, ray.max_fraction, visit);
  return nearest;
}

bool World::raycast_any(const Ray &ray, const QueryFilter &filter) const
{
  bool is_hit = false;
  const auto visit = [&](i32 index, f32 limit) {
    const ColliderRecord &collider = impl_->colliders[index];
    is_hit = collider.shape.raycast(ray, collider.world_pose).has_value() && impl_->accepts(index, filter);
    return is_hit ? -1.0f : limit;
  };
  impl_->raycast_trees(ray.origin, ray.direction, {}, ray.max_fraction, visit);
  return is_hit;
}

Array<RayHit> World::raycast_all(const Ray &ray, const QueryFilter &filter) const
{
  Array<RayHit> hits;
  const auto visit = [&](i32 index, f32 limit) {
    const ColliderRecord &collider = impl_->colliders[index];
    const auto hit = collider.shape.raycast(ray, collider.world_pose);
    if (hit && impl_->accepts(index, filter)) {
      hits.push_back({impl_->collider_handle(index), hit->point, hit->normal, hit->fraction, hit->triangle});
    }
    return limit;
  };
  impl_->raycast_trees(ray.origin, ray.direction, {}, ray.max_fraction, visit);
  std::sort(hits.begin(), hits.end(), [](const RayHit &a, const RayHit &b) {
    return std::pair(a.fraction, a.collider.index()) < std::pair(b.fraction, b.collider.index());
  });
  return hits;
}

namespace {

// Sweeps `cloud`, the points of `shape`, against a surface. Everything is in the space of the surface.
CastResult cast_against_surface(
  const Shape &surface,
  const Shape &shape,
  const PointCloud &cloud,
  const Transform &start,
  Vec3 motion,
  f32 max_fraction,
  f32 target)
{
  Aabb swept = shape.bounds(start);
  swept.add(Aabb{swept.lo + motion * max_fraction, swept.hi + motion * max_fraction});
  CastResult nearest;
  PointCloud triangle;
  for_each_triangle(surface, swept, [&](i32, const Vec3 corners[3], EdgeFlags) {
    const Vec3 normal = cross(corners[1] - corners[0], corners[2] - corners[0]);
    const bool hits_back = dot(normal, motion) > 0;
    if (hits_back) {
      return true;
    }

    triangle.set_points(corners, 3, 0);
    const CastResult hit = cast_shape(triangle, cloud, start, motion, max_fraction, target);
    if (hit.hit && (!nearest.hit || hit.fraction < nearest.fraction)) {
      nearest = hit;
      max_fraction = hit.fraction;
      if (nearest.normal == Vec3{}) {
        nearest.normal = normalize(normal);
      }
    }
    return max_fraction > 0;
  });
  return nearest;
}

} // namespace

std::optional<CastHit> World::shape_cast(
  const Shape &shape,
  const Transform &start,
  Vec3 motion,
  const QueryFilter &filter) const
{
  detail::require(shape.is_convex(), "shape_cast() needs a convex shape");
  const PointCloud cloud(shape);
  const Aabb box = shape.bounds(start);
  const Vec3 half_extents = box.half_extents();
  const f32 target = 1e-4f * min_component(half_extents);

  std::optional<CastHit> nearest;
  const auto visit = [&](i32 index, f32 limit) {
    const ColliderRecord &collider = impl_->colliders[index];
    if (!impl_->accepts(index, filter)) {
      return limit;
    }

    const Transform &pose = collider.world_pose;
    const Transform local_start = relative_to(pose, start);
    const Vec3 local_motion = inverse_rotate(pose.rotation, motion);
    CastResult hit;
    if (collider.shape.is_convex()) {
      const PointCloud obstacle(collider.shape);
      hit = cast_shape(obstacle, cloud, local_start, local_motion, limit, target);
    } else {
      hit = cast_against_surface(collider.shape, shape, cloud, local_start, local_motion, limit, target);
    }
    const bool is_nearest = !nearest ||
      std::pair(hit.fraction, u32(index)) < std::pair(nearest->fraction, nearest->collider.index());
    if (!hit.hit || !is_nearest) {
      return limit;
    }

    const bool has_normal = !(hit.normal == Vec3{});
    const bool has_point = has_normal || hit.fraction != 0;
    nearest = CastHit{
      impl_->collider_handle(index),
      has_point ? pose * hit.point : start.position,
      has_normal ? rotate(pose.rotation, hit.normal) : normalize(-motion, {0, 1, 0}),
      hit.fraction};
    return hit.fraction;
  };
  impl_->raycast_trees(box.center(), motion, half_extents, 1, visit);
  return nearest;
}

namespace {

// Makes the order independent of that of the trees.
void sort_by_index(Array<Collider> &colliders)
{
  std::sort(colliders.begin(), colliders.end(), [](const Collider &a, const Collider &b) {
    return a.index() < b.index();
  });
}

} // namespace

Array<Collider> World::overlap(const Shape &shape, const Transform &pose, const QueryFilter &filter) const
{
  Array<Collider> found;
  const auto visit = [&](const Collider &collider) {
    found.push_back(collider);
    return true;
  };
  for_each_overlap(shape, pose, visit, filter);
  sort_by_index(found);
  return found;
}

bool World::overlaps(const Shape &shape, const Transform &pose, const QueryFilter &filter) const
{
  bool is_overlapping = false;
  const auto visit = [&](const Collider &) {
    is_overlapping = true;
    return false;
  };
  for_each_overlap(shape, pose, visit, filter);
  return is_overlapping;
}

void World::for_each_overlap(
  const Shape &shape,
  const Transform &pose,
  detail::FunctionRef<bool(const Collider &)> visit,
  const QueryFilter &filter) const
{
  const Aabb box = shape.bounds(pose);
  impl_->query_trees(box, [&](i32 index) {
    const ColliderRecord &collider = impl_->colliders[index];
    const bool is_testable = shape.is_convex() || collider.shape.is_convex();
    const bool is_overlapping = is_testable && collider.bounds.overlaps(box) &&
      tumble::overlaps(shape, pose, collider.shape, collider.world_pose);
    return !is_overlapping || !impl_->accepts(index, filter) || visit(impl_->collider_handle(index));
  });
}

Array<Collider> World::overlap(const Aabb &box, const QueryFilter &filter) const
{
  Array<Collider> found;
  const auto visit = [&](i32 index) {
    if (impl_->colliders[index].bounds.overlaps(box) && impl_->accepts(index, filter)) {
      found.push_back(impl_->collider_handle(index));
    }
    return true;
  };
  impl_->query_trees(box, visit);
  sort_by_index(found);
  return found;
}

Array<Collider> World::overlap(Vec3 point, const QueryFilter &filter) const
{
  Array<Collider> found;
  const auto visit = [&](i32 index) {
    const ColliderRecord &collider = impl_->colliders[index];
    if (collider.shape.contains(point, collider.world_pose) && impl_->accepts(index, filter)) {
      found.push_back(impl_->collider_handle(index));
    }
    return true;
  };
  impl_->query_trees({point, point}, visit);
  sort_by_index(found);
  return found;
}

namespace {

// Calls visit(collider of a, collider of b) for the pairs that can be tested and are at most `margin` apart.
template <class Visit>
void for_each_near_pair(const Body &a, const Body &b, f32 margin, Visit &&visit)
{
  const Array<Collider> colliders_b = b.colliders();
  for (const Collider &collider_a : a.colliders()) {
    const Aabb box = collider_a.bounds().expanded(margin);
    for (const Collider &collider_b : colliders_b) {
      const bool is_testable = collider_a.shape().is_convex() || collider_b.shape().is_convex();
      if (is_testable && box.overlaps(collider_b.bounds())) {
        visit(collider_a, collider_b);
      }
    }
  }
}

} // namespace

bool World::overlaps(const Body &a, const Body &b) const
{
  impl_->index_of(a);
  impl_->index_of(b);
  bool is_overlapping = false;
  for_each_near_pair(a, b, 0, [&](const Collider &x, const Collider &y) {
    is_overlapping = is_overlapping || tumble::overlaps(x.shape(), x.world_transform(), y.shape(), y.world_transform());
  });
  return is_overlapping;
}

Array<ContactManifold> World::collide(const Body &a, const Body &b, f32 margin) const
{
  impl_->index_of(a);
  impl_->index_of(b);
  Array<ContactManifold> result;
  for_each_near_pair(a, b, margin, [&](const Collider &x, const Collider &y) {
    const Array<ContactManifold>
      manifolds = tumble::collide(x.shape(), x.world_transform(), y.shape(), y.world_transform(), margin);
    result.insert(result.end(), manifolds.begin(), manifolds.end());
  });
  return result;
}

ContactInfo WorldImpl::contact_info(i32 index, ContactManifold (&storage)[manifold_limit]) const
{
  const ContactRecord &contact = contacts[index];
  const Vec3 center = bodies[contact.body_a].center_of_mass;
  std::size_t count = 0;
  for (i32 slot = 0; slot < contact.manifold_slots; slot++) {
    const Manifold &manifold = contact.manifold(slot);
    if (manifold.count == 0) {
      continue;
    }

    ContactManifold &result = storage[count++];
    result.normal = manifold.normal;
    result.point_count = manifold.count;
    for (i32 i = 0; i < manifold.count; i++) {
      const ManifoldPoint &point = manifold.points[i];
      result.points[i] = {center + point.arm_a, point.separation, point.impulse * f32(options.substeps)};
    }
  }
  return {collider_handle(contact.collider_a), collider_handle(contact.collider_b), {storage, count}};
}

void World::for_each_contact(detail::FunctionRef<void(const ContactInfo &)> visit) const
{
  ContactManifold storage[manifold_limit];
  for (std::size_t i = 0; i < impl_->contacts.size(); i++) {
    const ContactRecord &contact = impl_->contacts[i];
    if (contact.alive && contact.touching && !contact.sensor) {
      visit(impl_->contact_info(i32(i), storage));
    }
  }
}

void World::for_each_contact(const Body &body, detail::FunctionRef<void(const ContactInfo &)> visit) const
{
  ContactManifold storage[manifold_limit];
  impl_->for_each_contact_of(impl_->index_of(body), [&](i32 index, i32) {
    const ContactRecord &contact = impl_->contacts[index];
    if (contact.touching && !contact.sensor) {
      visit(impl_->contact_info(index, storage));
    }
  });
}

void World::for_each_contact(
  const Shape &shape,
  const Transform &pose,
  detail::FunctionRef<void(const ShapeContact &)> visit,
  f32 margin,
  const QueryFilter &filter) const
{
  detail::require(shape.is_convex(), "for_each_contact() needs a convex shape");
  detail::require(margin >= 0, "the margin of for_each_contact() is negative");
  const Aabb box = shape.bounds(pose).expanded(margin);
  ContactManifold manifolds[manifold_limit];
  impl_->query_trees(box, [&](i32 index) {
    const ColliderRecord &collider = impl_->colliders[index];
    if (!collider.bounds.overlaps(box) || !impl_->accepts(index, filter)) {
      return true;
    }
    const i32 count = tumble::collide(shape, pose, collider.shape, collider.world_pose, margin, manifolds);
    if (count > 0) {
      visit({impl_->collider_handle(index), {manifolds, std::size_t(count)}});
    }
    return true;
  });
}

} // namespace tumble
