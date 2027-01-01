#include "world/surroundings.hpp"
#include "geometry/primitives.hpp"
#include "geometry/shape_cast.hpp"

namespace tumble {

void Surroundings::gather(const Aabb &region)
{
  region_ = region;
  solid_count_ = 0;
  patch_count_ = 0;
  more_solids_.clear();
  more_patches_.clear();

  Scratch<i32, inline_obstacles> obstacles;
  Array<i32> more_obstacles;
  i32 count = 0;
  const Aabb world_region{region.lo + origin_, region.hi + origin_};
  world_.query_trees(world_region, [&](i32 index) {
    const ColliderRecord &collider = world_.colliders[index];
    const bool is_obstacle = !collider.trigger && collider.bounds.overlaps(world_region) &&
      world_.accepts(index, filter_);
    if (!is_obstacle) {
      return true;
    }
    if (count < inline_obstacles) {
      obstacles[count++] = index;
    } else {
      more_obstacles.push_back(index);
    }
    return true;
  });

  // The result must not depend on the order of the trees.
  std::span<i32> sorted{obstacles.data(), std::size_t(count)};
  if (!more_obstacles.empty()) {
    more_obstacles.insert(more_obstacles.end(), sorted.begin(), sorted.end());
    sorted = more_obstacles;
  }
  std::sort(sorted.begin(), sorted.end());
  for (const i32 index : sorted) {
    if (world_.colliders[index].shape.is_convex()) {
      add_solid(index);
    } else {
      add_surface(index, region);
    }
  }
}

void Surroundings::add_solid(i32 index)
{
  const ColliderRecord &collider = world_.colliders[index];
  const Solid solid{
    index,
    {collider.world_pose.position - origin_, collider.world_pose.rotation},
    {collider.bounds.lo - origin_, collider.bounds.hi - origin_}};
  if (solid_count_ < inline_solids) {
    solids_[solid_count_] = solid;
  } else {
    more_solids_.push_back(solid);
  }
  solid_count_++;
}

Surroundings::Patch &Surroundings::add_patch(i32 collider, f32 cos_smooth)
{
  Patch *patch = nullptr;
  if (patch_count_ < inline_patches) {
    patch = &patches_[patch_count_];
  } else {
    patch = &more_patches_.emplace_back();
  }
  patch_count_++;
  patch->collider = collider;
  patch->cos_smooth = cos_smooth;
  patch->triangles.count = 0;
  return *patch;
}

void Surroundings::add_surface(i32 index, const Aabb &region)
{
  const ColliderRecord &collider = world_.colliders[index];
  const Transform pose{collider.world_pose.position - origin_, collider.world_pose.rotation};
  const Mat3 rotation = to_mat3(pose.rotation);
  const Aabb local_region = transform_box({inverse_transform(pose, {}), conjugate(pose.rotation)}, region);
  const f32 cos_smooth = cos_smooth_edge(collider.shape);
  Patch *patch = nullptr;
  for_each_triangle(collider.shape, local_region, [&](i32 triangle, const Vec3(&corners)[3], EdgeFlags active_edges) {
    if (!patch || patch->triangles.count == 8) {
      patch = &add_patch(index, cos_smooth);
    }
    const Vec3 moved[3] = {
      rotation * corners[0] + pose.position,
      rotation * corners[1] + pose.position,
      rotation * corners[2] + pose.position};
    patch->triangles.add(triangle, moved, active_edges);
    return true;
  });
}

// The normals of a solid that meet at a point on its surface.
Vec3 Surroundings::flattest_normal(const Solid &solid, Vec3 point, Vec3 contact_normal) const
{
  constexpr f32 tolerance = 0.002f;
  const Shape &shape = world_.colliders[solid.collider].shape;
  if (shape.type() <= ShapeType::capsule) {
    return contact_normal;
  }

  const Vec3 local_point = inverse_transform(solid.pose, point);
  const Vec3 local_up = inverse_rotate(solid.pose.rotation, up_);
  Vec3 flattest = inverse_rotate(solid.pose.rotation, contact_normal);
  f32 best = dot(flattest, local_up);
  const auto consider = [&](Vec3 normal, f32 distance) {
    const f32 alignment = dot(normal, local_up);
    if (std::fabs(distance) < tolerance && alignment > best) {
      best = alignment;
      flattest = normal;
    }
  };
  if (shape.type() == ShapeType::box) {
    for (i32 axis = 0; axis < 3; axis++) {
      Vec3 normal;
      normal[axis] = local_up[axis] < 0 ? -1.0f : 1.0f;
      consider(normal, dot(normal, local_point) - shape.half_extents()[axis]);
    }
  } else {
    const HullView hull = shape.hull_data()->view();
    for (i32 face = 0; face < hull.face_count; face++) {
      consider(hull.normal(face), dot(hull.normal(face), local_point) - hull.offset(face));
    }
  }
  return rotate(solid.pose.rotation, flattest);
}

namespace {

// Keeps one touch per direction, because triangles that share an edge all report it.
class TouchList {
public:
  TouchList(Touch (&touches)[Surroundings::touch_limit], Vec3 up) : touches_(touches), up_(up)
  {
  }

  void add(const Touch &touch)
  {
    for (i32 i = 0; i < count_; i++) {
      Touch &known = touches_[i];
      if (dot(known.normal, touch.normal) < 0.9999f) {
        continue;
      }

      const bool meets_known = length_squared(known.point - touch.point) < 1e-6f;
      const bool is_flatter = dot(touch.surface_normal, up_) > dot(known.surface_normal, up_);
      if (meets_known && is_flatter) {
        known.surface_normal = touch.surface_normal;
      } else if (!meets_known && touch.separation < known.separation) {
        known = touch;
      }
      return;
    }
    if (count_ < Surroundings::touch_limit) {
      touches_[count_++] = touch;
    }
  }

  i32 count() const
  {
    return count_;
  }

private:
  Touch (&touches_)[Surroundings::touch_limit];
  Vec3 up_;
  i32 count_ = 0;
};

Vec3 vector_at(const f32 (&vectors)[3][8], i32 lane)
{
  return {vectors[0][lane], vectors[1][lane], vectors[2][lane]};
}

} // namespace

i32 Surroundings::find_touches(const RoundCore &core, f32 reach, Touch (&touches)[touch_limit]) const
{
  TouchList list(touches, up_);
  for (i32 i = 0; i < patch_count_; i++) {
    const Patch &current = patch(i);
    CoreDistances closest;
    find_core_distances(core, current.triangles, core.radius + reach, closest);
    for (u32 lanes = closest.lanes; lanes != 0; lanes &= lanes - 1) {
      const i32 lane = std::countr_zero(lanes);
      const TriangleBatch &batch = current.triangles;
      const Vec3 corners[3] = {batch.corner(0, lane), batch.corner(1, lane), batch.corner(2, lane)};
      const Vec3 triangle_normal = vector_at(closest.triangle_normal, lane);
      const Triangle triangle{corners, triangle_normal, batch.active_edges[lane], current.cos_smooth};
      const Vec3 point = vector_at(closest.on_triangle, lane);
      const f32 distance = closest.distance[lane];
      if (distance <= deep_core_distance * core.radius) {
        const f32 first_height = dot(triangle_normal, core.first() - corners[0]);
        const f32 last_height = dot(triangle_normal, core.last() - corners[0]);
        const f32 separation = std::min(first_height, last_height) - core.radius;
        list.add({triangle_normal, separation, point, triangle_normal, current.collider});
        continue;
      }

      Vec3 normal = (vector_at(closest.on_core, lane) - point) * (1 / distance);
      if (!triangle.allows(normal)) {
        const bool rolls_over_smooth_edge = dot(normal, triangle_normal) >= triangle.cos_smooth;
        if (!rolls_over_smooth_edge) {
          continue;
        }
        normal = triangle_normal;
      }
      list.add({normal, distance - core.radius, point, triangle_normal, current.collider});
    }
  }

  if (solid_count_ == 0) {
    return list.count();
  }
  const Aabb bounds{
    min(core.first(), core.last()) - Vec3::splat(core.radius + reach),
    max(core.first(), core.last()) + Vec3::splat(core.radius + reach)};
  const f32 core_length = length(core.last() - core.first());
  const Shape shape = core.count == 1 ? Shape::sphere(core.radius) : Shape::capsule(core.radius, core_length * 0.5f);
  const Transform pose{(core.first() + core.last()) * 0.5f, Quat::between({0, 1, 0}, up_)};
  for (i32 i = 0; i < solid_count_; i++) {
    const Solid &current = solid(i);
    if (!current.bounds.overlaps(bounds)) {
      continue;
    }

    ContactManifold manifolds[manifold_limit];
    const Shape &obstacle = world_.colliders[current.collider].shape;
    if (collide(shape, pose, obstacle, current.pose, reach, manifolds) == 0) {
      continue;
    }
    const ContactManifold &manifold = manifolds[0];
    const ContactPoint *deepest = &manifold.points[0];
    for (i32 k = 1; k < manifold.point_count; k++) {
      if (manifold.points[k].separation < deepest->separation) {
        deepest = &manifold.points[k];
      }
    }
    const Vec3 normal = -manifold.normal;
    const Vec3 point = deepest->position - normal * (deepest->separation * 0.5f);
    list.add({normal, deepest->separation, point, flattest_normal(current, point, normal), current.collider});
  }
  return list.count();
}

Landing Surroundings::lower(Vec3 center, f32 radius, f32 distance, f32 cos_slope) const
{
  // Ground may be found a little below the first obstacle, because the character often touches a wall or a steep slope
  // next to it as well.
  constexpr f32 tolerance = 0.02f;
  const Vec3 motion = -up_ * (distance + tolerance);
  const f32 to_distance = distance + tolerance;
  Landing landing{distance, {.normal = {}, .separation = FLT_MAX, .point = {}, .surface_normal = {}, .collider = -1}};
  f32 first = FLT_MAX;
  f32 best_alignment = 0;
  const auto consider = [&](f32 fraction, Vec3 point, Vec3 surface_normal, i32 collider) {
    const f32 hit_distance = fraction * to_distance;
    first = std::min(first, hit_distance);
    const f32 alignment = dot(surface_normal, up_);
    if (alignment < cos_slope) {
      return;
    }

    constexpr f32 same_distance = 1e-4f;
    const bool is_nearer = hit_distance < landing.ground.separation - same_distance;
    const bool is_flatter = hit_distance < landing.ground.separation + same_distance && alignment > best_alignment;
    if (is_nearer || is_flatter) {
      const Vec3 normal = (center + motion * fraction - point) * (1 / radius);
      landing.ground = {normal, hit_distance, point, surface_normal, collider};
      best_alignment = alignment;
    }
  };

  for (i32 i = 0; i < patch_count_; i++) {
    const Patch &current = patch(i);
    SphereHits hits;
    sweep_sphere(center, radius, motion, 1, current.triangles, hits);
    for (u32 lanes = hits.lanes; lanes != 0; lanes &= lanes - 1) {
      const i32 lane = std::countr_zero(lanes);
      const Vec3 normal = vector_at(hits.triangle_normal, lane);
      consider(hits.fraction[lane], vector_at(hits.point, lane), normal, current.collider);
    }
  }

  if (solid_count_ > 0) {
    Aabb swept{center, center};
    swept.add(center + motion);
    swept = swept.expanded(radius);
    PointCloud sphere;
    const Vec3 origin{};
    sphere.set_points(&origin, 1, radius);
    for (i32 i = 0; i < solid_count_; i++) {
      const Solid &current = solid(i);
      if (!current.bounds.overlaps(swept)) {
        continue;
      }

      const PointCloud obstacle(world_.colliders[current.collider].shape);
      const Vec3 local_motion = inverse_rotate(current.pose.rotation, motion);
      const Transform start = relative_to(current.pose, {center, {}});
      const CastResult hit = cast_shape(obstacle, sphere, start, local_motion, 1, 1e-4f * radius);
      if (!hit.hit || hit.normal == Vec3{}) {
        continue;
      }
      const Vec3 normal = rotate(current.pose.rotation, hit.normal);
      if (dot(normal, motion) >= 0) {
        continue;
      }
      const Vec3 point = current.pose * hit.point;
      consider(hit.fraction, point, flattest_normal(current, point, normal), current.collider);
    }
  }

  landing.distance = std::min(distance, first);
  if (landing.ground.separation > landing.distance + tolerance) {
    landing.ground.collider = -1;
  }
  return landing;
}

} // namespace tumble
