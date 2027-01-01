#pragma once

#include "solver/joint_group.hpp"
#include "solver/wide_state.hpp"

namespace tumble {

/// One scalar constraint per lane: the direction in which it pushes B, and the torques on both bodies.
struct JointRow {
  Vec3x8 linear;
  Vec3x8 angular_a;
  Vec3x8 angular_b;

  static TUMBLE_INLINE JointRow around(const Vec3x8 &axis)
  {
    return {Vec3x8::zero(), axis, axis};
  }
};

// The fastest position corrections, so that joining bodies that are far apart doesn't fling them around.
inline constexpr f32 max_joint_push_speed = 30;
inline constexpr f32 max_limit_push_speed = 10;

/// The velocity that corrects an error.
TUMBLE_INLINE Vec3x8 push_velocity(const Vec3x8 &error, Float8 bias_rate)
{
  const Float8 limit(max_joint_push_speed);
  const Float8 speed = sqrt(dot(error, error)) * bias_rate;
  const Float8 scale = select(speed > limit, limit / max(speed, Float8(1e-30f)), Float8(1.0f));
  return error * (bias_rate * scale);
}

TUMBLE_INLINE Float8 push_velocity(Float8 error, Float8 bias_rate)
{
  return max(Float8(-max_joint_push_speed), min(Float8(max_joint_push_speed), error * bias_rate));
}

/// The bodies of a group at their current poses, and their velocities while the group is being solved.
struct JointBodies {
  JointGroup &group;
  Velocity8 velocity_a;
  Velocity8 velocity_b;
  Quatx8 turn_a;
  Quatx8 turn_b;
  // From the centres of mass to the anchors.
  Vec3x8 arm_a;
  Vec3x8 arm_b;
  // From anchor A to anchor B.
  Vec3x8 gap;

  TUMBLE_INLINE JointBodies(JointGroup &joint_group, const BodyState *states)
      : group(joint_group), velocity_a(gather_velocity(states, joint_group.state_a)),
        velocity_b(gather_velocity(states, joint_group.state_b))
  {
    const Pose8 pose_a = gather_pose(states, group.state_a);
    const Pose8 pose_b = gather_pose(states, group.state_b);
    turn_a = pose_a.turn;
    turn_b = pose_b.turn;
    arm_a = rotate(turn_a, group.start_arm_a);
    arm_b = rotate(turn_b, group.start_arm_b);
    gap = group.start_offset + (pose_b.movement - pose_a.movement) + arm_b - arm_a;
  }

  TUMBLE_INLINE void store(BodyState *states) const
  {
    scatter_velocity(states, group.state_a, group.dynamic_a, velocity_a);
    scatter_velocity(states, group.state_b, group.dynamic_b, velocity_b);
  }

  TUMBLE_INLINE Quatx8 frame_a() const
  {
    return turn_a * group.start_frame_a;
  }

  TUMBLE_INLINE Quatx8 frame_b() const
  {
    return turn_b * group.start_frame_b;
  }

  TUMBLE_INLINE Vec3x8 angular_velocity() const
  {
    return velocity_b.angular - velocity_a.angular;
  }

  TUMBLE_INLINE void apply_angular(const Vec3x8 &impulse)
  {
    velocity_a.angular = velocity_a.angular - group.inv_inertia_a * impulse;
    velocity_b.angular = velocity_b.angular + group.inv_inertia_b * impulse;
  }

  TUMBLE_INLINE void apply(const Vec3x8 &linear, const Vec3x8 &angular_a, const Vec3x8 &angular_b)
  {
    velocity_a.linear = velocity_a.linear - mul(linear, group.inv_mass_a);
    velocity_b.linear = velocity_b.linear + mul(linear, group.inv_mass_b);
    velocity_a.angular = velocity_a.angular - group.inv_inertia_a * angular_a;
    velocity_b.angular = velocity_b.angular + group.inv_inertia_b * angular_b;
  }

  TUMBLE_INLINE void apply(const JointRow &row, Float8 impulse)
  {
    apply(row.linear * impulse, row.angular_a * impulse, row.angular_b * impulse);
  }

  TUMBLE_INLINE Float8 speed(const JointRow &row) const
  {
    return dot(row.linear, velocity_b.linear - velocity_a.linear) + dot(row.angular_b, velocity_b.angular) -
      dot(row.angular_a, velocity_a.angular);
  }

  /// How much an impulse along one row changes the speed along another.
  TUMBLE_INLINE Float8 inv_mass(const JointRow &a, const JointRow &b) const
  {
    return dot(mul(a.linear, group.inv_mass_a + group.inv_mass_b), b.linear) +
      dot(a.angular_a, group.inv_inertia_a * b.angular_a) + dot(a.angular_b, group.inv_inertia_b * b.angular_b);
  }

  /// The row of a slider along an axis that is fixed to A.
  TUMBLE_INLINE JointRow slider_row(const Vec3x8 &axis) const
  {
    return {axis, cross(gap + arm_a, axis), cross(arm_b, axis)};
  }

  /// The row of a distance joint.
  TUMBLE_INLINE JointRow distance_row() const
  {
    const Vec3x8 axis = distance_axis();
    return {axis, cross(arm_a, axis), cross(arm_b, axis)};
  }

  TUMBLE_INLINE Vec3x8 distance_axis() const
  {
    return normalize(gap, {Float8::zero(), Float8(1.0f), Float8::zero()});
  }
};

/// The axis around which a ball joint leaves its cone. `x_a`, `y_a` and `x_b` are axes of the joint frames.
TUMBLE_INLINE Vec3x8 cone_axis(const Vec3x8 &x_a, const Vec3x8 &y_a, const Vec3x8 &x_b)
{
  return normalize(cross(x_a, x_b), y_a);
}

/// The axis around which the twist of a ball joint changes.
TUMBLE_INLINE Vec3x8 twist_axis(const Vec3x8 &x_a, const Vec3x8 &x_b)
{
  return (x_a + x_b) * (Float8(1.0f) / max(Float8(0.2f), Float8(1.0f) + dot(x_a, x_b)));
}

/// Rotation of B relative to A around their common x axis, in [-pi, pi].
TUMBLE_INLINE Float8 twist_angle(const Quatx8 &frame_a, const Quatx8 &frame_b)
{
  const Quatx8 relative = conjugate(frame_a) * frame_b;
  // With w >= 0 the result of atan2 needs no unwrapping.
  const Float8 sign = select(relative.w < Float8::zero(), Float8(-1.0f), Float8(1.0f));
  return Float8(2.0f) * atan2(relative.v.x * sign, relative.w * sign);
}

/// Adds full turns to `angle` to bring it as close as possible to `reference`.
TUMBLE_INLINE Float8 unwrap(Float8 angle, Float8 reference)
{
  return madd(Float8(2 * pi), round((reference - angle) * Float8(0.5f / pi)), angle);
}

} // namespace tumble
