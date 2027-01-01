#include "geometry/primitives.hpp"
#include "geometry/shape_cast.hpp"
#include "geometry/surface.hpp"
#include "world/world_impl.hpp"

namespace tumble {
namespace {

// A convex collider of a body that moves to another pose. Its points are relative to the centre of mass, in the axes of
// the body.
class MovingCollider {
public:
  MovingCollider(const BodyRecord &body, const ColliderRecord &collider, const Transform &target);

  // Of the whole motion.
  const Aabb &bounds() const
  {
    return bounds_;
  }

  Vec3 center_at_start() const
  {
    return start_ * center_;
  }

  Vec3 center_at_target() const
  {
    return target_ * center_;
  }

  f32 free_fraction(const PointCloud &obstacle, const Transform &obstacle_pose, f32 margin, f32 limit) const;

private:
  alignas(32) f32 rotated_[3][Shape::max_hull_vertices];
  PointCloud cloud_;
  // A smaller ball around the centre of the shape.
  PointCloud core_;
  Transform start_;
  Transform target_;
  Aabb bounds_;
  Vec3 center_{};
  f32 reach_ = 0;
};

MovingCollider::MovingCollider(const BodyRecord &body, const ColliderRecord &collider, const Transform &target)
    : start_{body.center_of_mass, body.rotation}, target_(target)
{
  const Transform local{collider.local_pose.position - body.local_center, collider.local_pose.rotation};
  const Mat3 rotation = to_mat3(local.rotation);
  const PointCloud shape(collider.shape);
  const i32 count = shape.count();
  for (i32 i = 0; i < count; i++) {
    const Vec3 point = rotation * shape.point(i) + local.position;
    for (i32 axis = 0; axis < 3; axis++) {
      rotated_[axis][i] = point[axis];
    }
    reach_ = std::max(reach_, length(point) + shape.radius());
    center_ += point;
  }
  center_ = center_ / f32(count);
  for (i32 axis = 0; axis < 3; axis++) {
    std::fill(rotated_[axis] + count, rotated_[axis] + pad8(count), rotated_[axis][0]);
  }

  const f32 *const coordinates[3] = {rotated_[0], rotated_[1], rotated_[2]};
  cloud_.set_borrowed(coordinates, count, shape.radius());
  core_.set_points(&center_, 1, 0.4f * collider.thickness);
  bounds_ = collider.shape.bounds(target * local);
  bounds_.add(collider.bounds);
}

f32 MovingCollider::free_fraction(const PointCloud &obstacle, const Transform &obstacle_pose, f32 margin, f32 limit)
  const
{
  const Quat to_obstacle = conjugate(obstacle_pose.rotation);
  const Sweep sweep{
    rotate(to_obstacle, start_.position - obstacle_pose.position),
    rotate(to_obstacle, target_.position - obstacle_pose.position),
    to_obstacle * start_.rotation,
    to_obstacle * target_.rotation,
    reach_};
  const f32 target_distance = 0.25f * margin;
  const ImpactResult impact = time_of_impact(obstacle, cloud_, sweep, limit, target_distance);
  if (impact.start_distance > margin) {
    return impact.fraction;
  }

  // Already in contact, which the solver handles. Only stop the core from passing through.
  const ImpactResult core_impact = time_of_impact(obstacle, core_, sweep, limit, target_distance);
  return core_impact.start_distance > target_distance ? core_impact.fraction : 1.0f;
}

} // namespace

f32 WorldImpl::free_fraction(i32 body_index, const Transform &target, bool against_moving) const
{
  const BodyRecord &body = bodies[body_index];
  f32 fraction = 1;
  for_each_collider_of(body_index, [&](i32 index) {
    const ColliderRecord &collider = colliders[index];
    if (collider.trigger || !collider.shape.is_convex()) {
      return;
    }

    const MovingCollider moving(body, collider, target);
    const auto visit = [&](i32 other_index) {
      const ColliderRecord &other = colliders[other_index];
      const bool is_obstacle = !other.trigger && should_collide(index, other_index) &&
        moving.bounds().overlaps(other.bounds);
      const bool is_bullet = against_moving && bodies[other.body].bullet;
      const bool is_filtered_out = pair_filter && pairs.find(PairMap::key_of(index, other_index)) < 0;
      if (!is_obstacle || is_bullet || is_filtered_out) {
        return true;
      }

      const f32 margin = std::min(0.02f, 0.1f * std::min(collider.thickness, other.thickness));
      PointCloud obstacle;
      const auto stop_at_obstacle = [&] {
        fraction = std::min(fraction, moving.free_fraction(obstacle, other.world_pose, margin, fraction));
      };
      if (other.shape.is_convex()) {
        obstacle.set(other.shape);
        stop_at_obstacle();
        return true;
      }

      const Vec3 from = inverse_transform(other.world_pose, moving.center_at_start());
      const Vec3 to = inverse_transform(other.world_pose, moving.center_at_target());
      const Quat to_surface = conjugate(other.world_pose.rotation);
      const Transform world_to_surface{rotate(to_surface, -other.world_pose.position), to_surface};
      const Aabb local_bounds = transform_box(world_to_surface, moving.bounds());
      for_each_triangle(other.shape, local_bounds, [&](i32, const Vec3 corners[3], EdgeFlags) {
        // Only the front of a triangle stops anything.
        const Vec3 normal = cross(corners[1] - corners[0], corners[2] - corners[0]);
        const bool starts_in_front = !(dot(normal, from - corners[0]) < 0);
        const bool approaches = !(dot(normal, to - from) >= 0);
        if (starts_in_front && approaches) {
          obstacle.set_points(corners, 3, 0);
          stop_at_obstacle();
        }
        return true;
      });
      return true;
    };
    static_tree.query(moving.bounds(), visit);
    if (against_moving) {
      moving_tree.query(moving.bounds(), visit);
    }
  });
  return fraction;
}

} // namespace tumble
