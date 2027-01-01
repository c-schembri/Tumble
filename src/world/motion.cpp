#include "geometry/primitives.hpp"
#include "geometry/shape_cast.hpp"
#include "world/world_impl.hpp"

namespace tumble {

bool WorldImpl::place_collider(ColliderRecord &collider, const BodyRecord &body)
{
  collider.world_pose = {
    body.center_of_mass + rotate(body.rotation, collider.local_pose.position - body.local_center),
    normalize(body.rotation * collider.local_pose.rotation)};
  collider.bounds = collider.shape.bounds(collider.world_pose);
  return !collider.fat_bounds.contains(collider.bounds);
}

void WorldImpl::move_until_impact(i32 index, const Transform &target, bool against_moving)
{
  BodyRecord &body = bodies[index];
  const Sweep sweep{body.center_of_mass, target.position, body.rotation, target.rotation};
  const Transform pose = sweep.at(free_fraction(index, target, against_moving));
  body.center_of_mass = pose.position;
  body.rotation = pose.rotation;
}

void WorldImpl::finish_bodies(f32 seconds)
{
  // Moves the colliders along. Those that leave their fat bounds get new ones and are marked as moved.
  const auto place_colliders = [&](i32 index) {
    const BodyRecord &body = bodies[index];
    BodyPlacement placement = BodyPlacement::within_bounds;
    for_each_collider_of(index, [&](i32 collider_index) {
      ColliderRecord &collider = colliders[collider_index];
      if (!place_collider(collider, body)) {
        return;
      }

      // Leave room in proportion to the size, and more along the direction of travel.
      const f32 size = max_component(collider.bounds.half_extents());
      const f32 margin = std::min(0.1f, 0.15f * size);
      const Vec3 travel = body.linear_velocity * (4 * seconds);
      const Vec3 ahead = max(Vec3::splat(-2 * size), min(Vec3::splat(2 * size), travel));
      collider.fat_bounds = collider.bounds.expanded(margin);
      collider.fat_bounds.lo += min(ahead, {});
      collider.fat_bounds.hi += max(ahead, {});
      collider.moved = true;
      placement = BodyPlacement::left_bounds;
    });
    return placement;
  };

  const auto finish_body = [&](i32 index, BodyState &state) {
    BodyRecord &body = bodies[index];
    const Vec3 start_center = body.center_of_mass;
    const Quat start_rotation = body.rotation;
    body.linear_velocity = state.linear_velocity;
    body.angular_velocity = state.angular_velocity;
    body.center_of_mass += state.movement;
    body.rotation = normalize(state.turn * body.rotation);
    body.force = {};
    body.torque = {};

    const f32 speed = length(body.linear_velocity) + length(body.angular_velocity) * body.reach;
    const bool is_still = body.is_dynamic() ? speed < options.sleep_speed : speed == 0;
    body.sleep_time = is_still && body.can_sleep ? body.sleep_time + seconds : 0;

    if (options.continuous && body.is_dynamic() && body.has_solid_collider) {
      const f32 turn = 2 * length(state.turn.xyz()) * body.reach;
      const bool may_tunnel = length(state.movement) + turn > 0.5f * body.thickness;
      if (may_tunnel && body.bullet) {
        // Bullets also look at moving bodies, whose final poses are not known yet. Keep the start for later.
        state.movement = start_center;
        state.turn = start_rotation;
        update_inertia(body);
        return BodyPlacement::unswept;
      }
      if (may_tunnel) {
        const Transform target{body.center_of_mass, body.rotation};
        body.center_of_mass = start_center;
        body.rotation = start_rotation;
        move_until_impact(index, target, false);
      }
    }
    update_inertia(body);
    return place_colliders(index);
  };

  const i32 count = i32(awake_bodies.size());
  body_placements.resize(static_cast<std::size_t>(count));
  jobs.parallel_for(count, 64, [&](i32 begin, i32 end) {
    for (i32 i = begin; i < end; i++) {
      body_placements[i] = finish_body(awake_bodies[i], states[i + 1]);
    }
  });

  for (i32 i = 0; i < count; i++) {
    if (body_placements[i] != BodyPlacement::unswept) {
      continue;
    }
    const i32 index = awake_bodies[i];
    BodyRecord &body = bodies[index];
    const Transform target{body.center_of_mass, body.rotation};
    body.center_of_mass = states[i + 1].movement;
    body.rotation = states[i + 1].turn;
    move_until_impact(index, target, true);
    update_inertia(body);
    body_placements[i] = place_colliders(index);
  }

  for (i32 i = 0; i < count; i++) {
    if (body_placements[i] != BodyPlacement::left_bounds) {
      continue;
    }
    for_each_collider_of(awake_bodies[i], [&](i32 collider_index) {
      const ColliderRecord &collider = colliders[collider_index];
      if (collider.moved) {
        moving_tree.enlarge(collider.leaf, collider.fat_bounds);
        moved_colliders.push_back(collider_index);
      }
    });
  }
}

} // namespace tumble
