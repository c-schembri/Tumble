#include "world/world_impl.hpp"

namespace tumble {
namespace {

void require_axis(const JointRecord &joint)
{
  const bool has_axis = joint.type == JointType::hinge || joint.type == JointType::slider ||
    joint.type == JointType::distance;
  detail::require(has_axis, "only hinge, slider and distance joints have limits, a motor and a spring");
}

} // namespace

bool Joint::is_valid() const
{
  return world_ && is_current(world_->joints, index_, generation_);
}

JointType Joint::type() const
{
  return WorldImpl::record_of(*this).type;
}

Body Joint::body_a() const
{
  return world_->body_handle(WorldImpl::record_of(*this).body_a);
}

Body Joint::body_b() const
{
  const i32 body = WorldImpl::record_of(*this).body_b;
  return body >= 0 ? world_->body_handle(body) : Body{};
}

Vec3 Joint::anchor_a() const
{
  return world_->frames_of(WorldImpl::record_of(*this)).a.position;
}

Vec3 Joint::anchor_b() const
{
  return world_->frames_of(WorldImpl::record_of(*this)).b.position;
}

f32 Joint::value() const
{
  return world_->joint_value(WorldImpl::record_of(*this));
}

f32 Joint::speed() const
{
  return world_->joint_speed(WorldImpl::record_of(*this));
}

std::optional<Range> Joint::limits() const
{
  return WorldImpl::record_of(*this).limits;
}

void Joint::set_limits(std::optional<Range> limits)
{
  JointRecord &joint = WorldImpl::record_of(*this);
  require_axis(joint);
  detail::require(!limits || limits->min <= limits->max, "the lower limit of a joint must not exceed the upper one");
  world_->require_idle();
  world_->wake_both(joint);
  joint.limits = limits;
  joint.lower_impulse = 0;
  joint.upper_impulse = 0;
  // The impulse of a rod.
  joint.linear_impulse.x = 0;
}

std::optional<Motor> Joint::motor() const
{
  return WorldImpl::record_of(*this).motor;
}

void Joint::set_motor(std::optional<Motor> motor)
{
  JointRecord &joint = WorldImpl::record_of(*this);
  require_axis(joint);
  detail::require(!motor || motor->max_force >= 0, "the force of a motor must not be negative");
  world_->require_idle();
  world_->wake_both(joint);
  joint.motor = motor;
  if (!motor) {
    joint.motor_impulse = 0;
  }
}

std::optional<Spring> Joint::spring() const
{
  return WorldImpl::record_of(*this).spring;
}

void Joint::set_spring(std::optional<Spring> spring)
{
  JointRecord &joint = WorldImpl::record_of(*this);
  require_axis(joint);
  detail::require(!spring || spring->frequency > 0, "the frequency of a spring must be positive");
  detail::require(!spring || spring->damping >= 0, "the damping of a spring must not be negative");
  world_->require_idle();
  world_->wake_both(joint);
  joint.spring = spring;
  if (!spring) {
    joint.spring_impulse = 0;
  }
}

void Joint::set_cone_limit(std::optional<f32> angle)
{
  JointRecord &joint = WorldImpl::record_of(*this);
  detail::require(joint.type == JointType::ball, "only ball joints have a cone");
  detail::require(!angle || *angle >= 0, "the angle of a cone must not be negative");
  world_->require_idle();
  world_->wake_both(joint);
  joint.cone_limit = angle;
  joint.cone_impulse = 0;
}

Vec3 Joint::reaction_force() const
{
  const JointRecord &joint = WorldImpl::record_of(*this);
  return joint.reaction_impulse * joint.inv_substep;
}

Vec3 Joint::reaction_torque() const
{
  const JointRecord &joint = WorldImpl::record_of(*this);
  return joint.reaction_angular_impulse * joint.inv_substep;
}

f32 Joint::motor_force() const
{
  const JointRecord &joint = WorldImpl::record_of(*this);
  return joint.motor_impulse * joint.inv_substep;
}

bool Joint::collides_connected() const
{
  return WorldImpl::record_of(*this).collide_connected;
}

void Joint::set_collide_connected(bool enabled)
{
  JointRecord &joint = WorldImpl::record_of(*this);
  world_->require_idle();
  if (joint.collide_connected == enabled) {
    return;
  }
  joint.collide_connected = enabled;
  world_->for_each_collider_of(joint.body_a, [&](i32 collider) {
    world_->refresh_contacts_of(collider);
  });
}

UserData Joint::user_data() const
{
  return WorldImpl::record_of(*this).user_data;
}

void Joint::set_user_data(UserData data)
{
  WorldImpl::record_of(*this).user_data = data;
}

void Joint::destroy()
{
  WorldImpl::record_of(*this);
  world_->destroy_joint(i32(index_));
}

} // namespace tumble
