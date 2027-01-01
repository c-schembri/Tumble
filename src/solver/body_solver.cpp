#include "solver/wide_state.hpp"
#include "world/world_impl.hpp"
#include <cstring>

namespace tumble {

struct alignas(64) BodyGroup {
  // Velocity that gravity, forces and torques add in every substep.
  Vec3x8 linear_gain;
  Vec3x8 angular_gain;
  // Factors per substep.
  Float8 linear_damping;
  Float8 angular_damping;
  Float8 squared_max_speed;
  Float8 squared_max_spin;
  // Lanes whose inertia differs between axes.
  Float8 is_gyroscopic;
  bool any_gyroscopic;
  // At the start of the step.
  Quatx8 rotation;
  // In body space. Set only for gyroscopic lanes.
  Symmetric3x8 inertia;
  Symmetric3x8 inv_inertia;
};

std::size_t body_group_size()
{
  return sizeof(BodyGroup);
}

void prepare_bodies(
  const WorldImpl &world,
  std::span<const i32> bodies,
  BodyGroup &group,
  BodyState *states,
  const StepContext &context)
{
  std::memset(static_cast<void *>(&group), 0, sizeof group);
  const f32 max_speed = world.options.max_linear_speed;
  // A quarter turn per substep.
  const f32 max_spin = 0.5f * pi * context.inv_substep;
  const f32 substep = context.substep;
  const Vec3 gravity = world.options.gravity;
  const i32 count = i32(bodies.size());
  u32 gyroscopic_lanes = 0;
  for (i32 i = 0; i < count; i++) {
    const BodyRecord &body = world.bodies[bodies[i]];
    states[i] = {};
    states[i].linear_velocity = body.linear_velocity;
    states[i].angular_velocity = body.angular_velocity;
    set_lane(group.rotation, i, body.rotation);
    if (!body.is_dynamic()) {
      lane(group.linear_damping, i) = 1;
      lane(group.angular_damping, i) = 1;
      lane(group.squared_max_speed, i) = FLT_MAX;
      lane(group.squared_max_spin, i) = FLT_MAX;
      continue;
    }

    const Vec3 free_gravity{
      body.locks.linear_x ? 0 : gravity.x,
      body.locks.linear_y ? 0 : gravity.y,
      body.locks.linear_z ? 0 : gravity.z};
    const Vec3 acceleration = free_gravity * body.gravity_scale + mul(body.force, body.inv_mass);
    set_lane(group.linear_gain, i, acceleration * substep);
    set_lane(group.angular_gain, i, body.inv_inertia * body.torque * substep);
    lane(group.linear_damping, i) = 1 / (1 + substep * body.linear_damping);
    lane(group.angular_damping, i) = 1 / (1 + substep * body.angular_damping);
    lane(group.squared_max_speed, i) = max_speed * max_speed;
    lane(group.squared_max_spin, i) = max_spin * max_spin;
    if (body.gyroscopic) {
      gyroscopic_lanes |= 1u << i;
      set_lane(group.inertia, i, Symmetric3(body.mass_properties.inertia));
      set_lane(group.inv_inertia, i, Symmetric3(body.inv_local_inertia));
    }
  }
  for (i32 i = count; i < 8; i++) {
    states[i] = {};
    set_lane(group.rotation, i, Quat{});
  }
  group.any_gyroscopic = gyroscopic_lanes != 0;
  group.is_gyroscopic = mask_of(gyroscopic_lanes);
}

void integrate_velocities(const BodyGroup *groups, i32 count, BodyState *states)
{
  for (i32 i = 0; i < count; i++) {
    const BodyGroup &group = groups[i];
    BodyState *const group_states = states + i * 8;
    Velocity8 velocity = load_velocity(group_states);
    velocity.linear = (velocity.linear + group.linear_gain) * group.linear_damping;
    velocity.angular = (velocity.angular + group.angular_gain) * group.angular_damping;
    store_velocity(group_states, velocity);
  }
}

namespace {

// Slows vectors down to a maximum. What is not a number becomes zero.
TUMBLE_INLINE Vec3x8 clamp_length(const Vec3x8 &v, Float8 squared_length, Float8 squared_max)
{
  const Float8 zero = Float8::zero();
  const Float8 shrunk = sqrt(squared_max / max(squared_length, Float8(1e-30f)));
  const Float8 is_finite = squared_length < Float8(FLT_MAX);
  const Float8 scale = select(squared_length <= squared_max, Float8(1.0f), select(is_finite, shrunk, zero));
  return select(scale > zero, v * scale, Vec3x8::zero());
}

// Rotates free bodies by the midpoint rule, which conserves their angular momentum exactly. `rotation` is that at the
// start of the substep. Returns the one at its end and updates the angular velocity.
TUMBLE_INLINE Quatx8 tumble_freely(
  const BodyGroup &group,
  const Quatx8 &rotation,
  Vec3x8 &angular_velocity,
  Float8 substep,
  Float8 half_substep)
{
  const Vec3x8 local_velocity = rotate(conjugate(rotation), angular_velocity);
  const Vec3x8 momentum = group.inertia * local_velocity;
  const Quatx8 half_turn = rotation_vector(local_velocity * half_substep);
  const Vec3x8 middle_velocity = group.inv_inertia * rotate(conjugate(half_turn), momentum);
  const Quatx8 turn = rotation_vector(middle_velocity * substep);
  const Quatx8 end_rotation = normalize(rotation * turn);
  angular_velocity = rotate(end_rotation, group.inv_inertia * rotate(conjugate(turn), momentum));
  return end_rotation;
}

} // namespace

void integrate_poses(const BodyGroup *groups, i32 count, BodyState *states, f32 substep)
{
  const Float8 step(substep);
  const Float8 half_step(0.5f * substep);
  for (i32 i = 0; i < count; i++) {
    const BodyGroup &group = groups[i];
    BodyState *const group_states = states + i * 8;
    Velocity8 velocity = load_velocity(group_states);
    Pose8 pose = load_pose(group_states);

    // Keep impossible setups finite.
    const Float8 squared_speed = dot(velocity.linear, velocity.linear);
    const Float8 squared_spin = dot(velocity.angular, velocity.angular);
    const Float8 is_slow = (squared_speed <= group.squared_max_speed) & (squared_spin <= group.squared_max_spin);
    const bool is_clamped = move_mask(is_slow) != all_lanes;
    if (is_clamped) {
      velocity.linear = clamp_length(velocity.linear, squared_speed, group.squared_max_speed);
      velocity.angular = clamp_length(velocity.angular, squared_spin, group.squared_max_spin);
    }

    pose.movement = madd(velocity.linear, step, pose.movement);
    const Quatx8 steady_turn = normalize(rotation_vector(velocity.angular * step) * pose.turn);
    const Float8 tumbles = group.is_gyroscopic & (squared_spin > Float8(1e-2f));
    const bool any_tumbles = group.any_gyroscopic && move_mask(tumbles) != 0;
    if (any_tumbles) {
      Vec3x8 angular_velocity = velocity.angular;
      const Quatx8 rotation = tumble_freely(group, pose.turn * group.rotation, angular_velocity, step, half_step);
      const Quatx8 turn = normalize(rotation * conjugate(group.rotation));
      velocity.angular = select(tumbles, angular_velocity, velocity.angular);
      pose.turn = {select(tumbles, turn.v, steady_turn.v), select(tumbles, turn.w, steady_turn.w)};
    } else {
      pose.turn = steady_turn;
    }

    if (any_tumbles || is_clamped) {
      store_velocity(group_states, velocity);
    }
    store_pose(group_states, pose);
  }
}

} // namespace tumble
