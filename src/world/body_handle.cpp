#include "world/checks.hpp"
#include "world/inertia.hpp"
#include "world/world_impl.hpp"

namespace tumble {

bool Body::is_valid() const
{
  return world_ && is_current(world_->bodies, index_, generation_);
}

BodyType Body::type() const
{
  return WorldImpl::record_of(*this).type;
}

void Body::set_type(BodyType type)
{
  WorldImpl::record_of(*this);
  world_->set_type(i32(index_), type);
}

Vec3 Body::position() const
{
  return transform().position;
}

Quat Body::rotation() const
{
  return WorldImpl::record_of(*this).rotation;
}

Transform Body::transform() const
{
  return WorldImpl::record_of(*this).transform();
}

void Body::set_transform(const Transform &pose)
{
  WorldImpl::record_of(*this);
  world_->set_transform(i32(index_), pose);
}

void Body::set_position(Vec3 position)
{
  set_transform({position, rotation()});
}

Motion Body::motion() const
{
  const BodyRecord &body = WorldImpl::record_of(*this);
  return {body.transform(), body.linear_velocity, body.angular_velocity};
}

void Body::set_motion(const Motion &motion)
{
  set_transform(motion.transform);
  set_linear_velocity(motion.linear_velocity);
  set_angular_velocity(motion.angular_velocity);
}

void Body::move_to(const Transform &target, f32 seconds)
{
  BodyRecord &body = WorldImpl::record_of(*this);
  detail::require(seconds > 0, "move_to() needs a positive time");
  detail::require(is_finite_pose(target), "the target of move_to() must be finite");

  // Take the shorter way around.
  const Quat target_rotation = normalize(target.rotation);
  Quat turn = target_rotation * conjugate(body.rotation);
  if (turn.w < 0) {
    turn = {-turn.x, -turn.y, -turn.z, -turn.w};
  }
  const f32 sine = length(turn.xyz());
  const f32 angle = 2 * detail::arc_tangent(sine, turn.w);
  const Vec3 angular_velocity = sine > 1e-9f ? turn.xyz() * (angle / (sine * seconds)) : Vec3{};
  const Vec3 target_center = target.position + rotate(target_rotation, body.local_center);
  const Vec3 linear_velocity = (target_center - body.center_of_mass) / seconds;

  const bool is_unchanged = linear_velocity == body.linear_velocity && angular_velocity == body.angular_velocity;
  if (!is_unchanged) {
    world_->wake_for_motion(i32(index_));
  }
  body.linear_velocity = linear_velocity;
  body.angular_velocity = angular_velocity;
}

Vec3 Body::to_world(Vec3 local_point) const
{
  return transform() * local_point;
}

Vec3 Body::to_local(Vec3 world_point) const
{
  return inverse_transform(transform(), world_point);
}

Vec3 Body::linear_velocity() const
{
  return WorldImpl::record_of(*this).linear_velocity;
}

void Body::set_linear_velocity(Vec3 velocity)
{
  BodyRecord &body = WorldImpl::record_of(*this);
  detail::require(is_finite(velocity), "a linear velocity must be finite");
  if (body.type == BodyType::static_body) {
    return;
  }
  if (!(velocity == Vec3{})) {
    world_->wake_for_motion(i32(index_));
  }
  body.linear_velocity = velocity;
  body.stop_locked_axes();
}

Vec3 Body::angular_velocity() const
{
  return WorldImpl::record_of(*this).angular_velocity;
}

void Body::set_angular_velocity(Vec3 velocity)
{
  BodyRecord &body = WorldImpl::record_of(*this);
  detail::require(is_finite(velocity), "an angular velocity must be finite");
  if (body.type == BodyType::static_body) {
    return;
  }
  if (!(velocity == Vec3{})) {
    world_->wake_for_motion(i32(index_));
  }
  body.angular_velocity = velocity;
  body.stop_locked_axes();
}

Vec3 Body::velocity_at(Vec3 world_point) const
{
  return WorldImpl::record_of(*this).velocity_at(world_point);
}

void Body::apply_force(Vec3 force)
{
  BodyRecord &body = WorldImpl::record_of(*this);
  detail::require(is_finite(force), "a force must be finite");
  if (body.is_dynamic()) {
    world_->wake(i32(index_));
    body.force += force;
  }
}

void Body::apply_force_at(Vec3 force, Vec3 world_point)
{
  apply_force(force);
  apply_torque(cross(world_point - center_of_mass(), force));
}

void Body::apply_torque(Vec3 torque)
{
  BodyRecord &body = WorldImpl::record_of(*this);
  detail::require(is_finite(torque), "a torque must be finite");
  if (body.is_dynamic()) {
    world_->wake(i32(index_));
    body.torque += torque;
  }
}

void Body::apply_impulse(Vec3 impulse)
{
  BodyRecord &body = WorldImpl::record_of(*this);
  detail::require(is_finite(impulse), "an impulse must be finite");
  if (body.is_dynamic()) {
    world_->wake(i32(index_));
    body.linear_velocity += mul(impulse, body.inv_mass);
  }
}

void Body::apply_impulse_at(Vec3 impulse, Vec3 world_point)
{
  apply_impulse(impulse);
  apply_angular_impulse(cross(world_point - center_of_mass(), impulse));
}

void Body::apply_angular_impulse(Vec3 impulse)
{
  BodyRecord &body = WorldImpl::record_of(*this);
  detail::require(is_finite(impulse), "an angular impulse must be finite");
  if (body.is_dynamic()) {
    world_->wake(i32(index_));
    body.angular_velocity += body.inv_inertia * impulse;
  }
}

Vec3 Body::pending_force() const
{
  return WorldImpl::record_of(*this).force;
}

Vec3 Body::pending_torque() const
{
  return WorldImpl::record_of(*this).torque;
}

void Body::clear_forces()
{
  BodyRecord &body = WorldImpl::record_of(*this);
  body.force = {};
  body.torque = {};
}

f32 Body::mass() const
{
  return WorldImpl::record_of(*this).mass_properties.mass;
}

Vec3 Body::center_of_mass() const
{
  return WorldImpl::record_of(*this).center_of_mass;
}

MassProperties Body::mass_properties() const
{
  return WorldImpl::record_of(*this).mass_properties;
}

void Body::set_mass_properties(const MassProperties &properties)
{
  BodyRecord &body = WorldImpl::record_of(*this);
  world_->require_idle();
  detail::require(properties.mass > 0 && std::isfinite(properties.mass), "a mass must be positive and finite");
  detail::require(is_finite(properties.center), "a centre of mass must be finite");
  detail::require(is_usable_inertia(properties.inertia), "an inertia must be positive definite");
  body.has_custom_mass = true;
  world_->apply_mass(i32(index_), properties);
  world_->wake(i32(index_));
}

void Body::set_mass(f32 mass)
{
  detail::require(mass > 0 && std::isfinite(mass), "a mass must be positive and finite");
  MassProperties properties = mass_properties();
  properties.inertia = properties.inertia * (mass / properties.mass);
  properties.mass = mass;
  set_mass_properties(properties);
}

void Body::reset_mass_properties()
{
  BodyRecord &body = WorldImpl::record_of(*this);
  world_->require_idle();
  body.has_custom_mass = false;
  world_->update_mass(i32(index_));
  world_->wake(i32(index_));
}

f32 Body::linear_damping() const
{
  return WorldImpl::record_of(*this).linear_damping;
}

void Body::set_linear_damping(f32 damping)
{
  WorldImpl::record_of(*this).linear_damping = std::max(0.0f, damping);
}

f32 Body::angular_damping() const
{
  return WorldImpl::record_of(*this).angular_damping;
}

void Body::set_angular_damping(f32 damping)
{
  WorldImpl::record_of(*this).angular_damping = std::max(0.0f, damping);
}

f32 Body::gravity_scale() const
{
  return WorldImpl::record_of(*this).gravity_scale;
}

void Body::set_gravity_scale(f32 scale)
{
  WorldImpl::record_of(*this).gravity_scale = scale;
  world_->wake(i32(index_));
}

AxisLock Body::locks() const
{
  return WorldImpl::record_of(*this).locks;
}

void Body::set_locks(AxisLock locks)
{
  BodyRecord &body = WorldImpl::record_of(*this);
  world_->require_idle();
  body.locks = locks;
  // Also stops the newly locked axes.
  world_->apply_mass(i32(index_), body.mass_properties);
  world_->wake(i32(index_));
}

bool Body::is_bullet() const
{
  return WorldImpl::record_of(*this).bullet;
}

void Body::set_bullet(bool enabled)
{
  WorldImpl::record_of(*this).bullet = enabled;
}

bool Body::is_awake() const
{
  return WorldImpl::record_of(*this).state != 0;
}

void Body::wake()
{
  WorldImpl::record_of(*this);
  world_->wake(i32(index_));
}

void Body::sleep()
{
  const BodyRecord &body = WorldImpl::record_of(*this);
  world_->require_idle();
  if (body.is_dynamic()) {
    world_->sleep_island(i32(index_));
  }
}

bool Body::can_sleep() const
{
  return WorldImpl::record_of(*this).can_sleep;
}

void Body::set_can_sleep(bool enabled)
{
  WorldImpl::record_of(*this).can_sleep = enabled;
  if (!enabled) {
    world_->wake(i32(index_));
  }
}

bool Body::is_enabled() const
{
  return WorldImpl::record_of(*this).enabled;
}

void Body::set_enabled(bool enabled)
{
  WorldImpl::record_of(*this);
  world_->set_enabled(i32(index_), enabled);
}

Collider Body::add_collider(const ColliderOptions &options)
{
  WorldImpl::record_of(*this);
  return world_->collider_handle(world_->add_collider(i32(index_), options));
}

Array<Collider> Body::colliders() const
{
  WorldImpl::record_of(*this);
  Array<Collider> result;
  world_->for_each_collider_of(i32(index_), [&](i32 collider) {
    result.push_back(world_->collider_handle(collider));
  });
  return result;
}

Array<Joint> Body::joints() const
{
  WorldImpl::record_of(*this);
  Array<Joint> result;
  world_->for_each_joint_of(i32(index_), [&](i32 joint, i32) {
    result.push_back(world_->joint_handle(joint));
  });
  return result;
}

Aabb Body::bounds() const
{
  WorldImpl::record_of(*this);
  Aabb box;
  world_->for_each_collider_of(i32(index_), [&](i32 index) {
    const ColliderRecord &collider = world_->colliders[index];
    box.add(collider.shape.bounds(world_->world_pose_of(collider)));
  });
  return box;
}

bool Body::contains(Vec3 world_point) const
{
  i32 index = WorldImpl::record_of(*this).first_collider;
  while (index >= 0) {
    const ColliderRecord &collider = world_->colliders[index];
    if (collider.shape.contains(world_point, world_->world_pose_of(collider))) {
      return true;
    }
    index = collider.next;
  }
  return false;
}

UserData Body::user_data() const
{
  return WorldImpl::record_of(*this).user_data;
}

void Body::set_user_data(UserData data)
{
  WorldImpl::record_of(*this).user_data = data;
}

void Body::destroy()
{
  WorldImpl::record_of(*this);
  world_->destroy_body(i32(index_));
}

} // namespace tumble
