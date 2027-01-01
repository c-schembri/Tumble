#pragma once

#include "solver/solver.hpp"
#include "solver/wide_math.hpp"

namespace tumble {

/// Eight joints of one type that share no dynamic body. Lanes without a certain option have it masked out.
struct alignas(64) JointGroup {
  // Indices of the body states.
  i32 state_a[8];
  i32 state_b[8];
  // Bits of the lanes whose body is dynamic.
  i32 dynamic_a;
  i32 dynamic_b;
  i32 lane_count;
  JointType type;
  // What any lane uses.
  bool any_turning_inertia;
  bool any_limits;
  bool any_motor;
  bool any_spring;
  bool any_cone;
  bool any_twist_limit;
  bool any_rod;
  JointRecord *joints[8];

  Vec3x8 inv_mass_a;
  Vec3x8 inv_mass_b;
  // At the start of the step and at the current orientation.
  Symmetric3x8 start_inv_inertia_a;
  Symmetric3x8 start_inv_inertia_b;
  Symmetric3x8 inv_inertia_a;
  Symmetric3x8 inv_inertia_b;
  // Lanes whose inertia depends on the orientation.
  Float8 inertia_turns_a;
  Float8 inertia_turns_b;
  // At the start of the step: from the centres of mass to the anchors, and from centre A to centre B.
  Vec3x8 start_arm_a;
  Vec3x8 start_arm_b;
  Vec3x8 start_offset;
  // World space frames at the start of the step. Their x axis is the axis of the joint.
  Quatx8 start_frame_a;
  Quatx8 start_frame_b;

  // Accumulated impulses of one substep.
  Vec3x8 linear_impulse;
  Vec3x8 angular_impulse;
  Float8 lower_impulse;
  Float8 upper_impulse;
  Float8 motor_impulse;
  Float8 spring_impulse;
  Float8 cone_impulse;
  Float8 twist_lower_impulse;
  Float8 twist_upper_impulse;

  Float8 has_limits;
  Float8 min_value;
  Float8 max_value;
  Float8 motor_speed;
  Float8 max_motor_impulse;
  Float8 has_spring;
  Float8 spring_bias_rate;
  Float8 spring_mass_scale;
  Float8 spring_impulse_scale;
  Float8 spring_target;
  Float8 has_cone;
  Float8 cone_limit;
  Float8 has_twist_limit;
  Float8 min_twist;
  Float8 max_twist;
  // Distance joints whose limits are equal.
  Float8 has_rod;
  Float8 rod_length;
  // Of hinges, including full turns.
  Float8 angle;

  // Effective masses of this substep.
  Symmetric3x8 point_mass;
  Symmetric3x8 turn_mass;
  Float8 pair_mass_11;
  Float8 pair_mass_12;
  Float8 pair_mass_22;
  Float8 axial_mass;
  Float8 cone_mass;
  Float8 twist_mass;

  Float8 axial_impulse() const
  {
    return lower_impulse - upper_impulse + motor_impulse + spring_impulse;
  }

  bool has_axial_controls() const
  {
    return any_limits || any_motor || any_spring;
  }
};

} // namespace tumble
