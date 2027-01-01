#include "solver/joint_masses.hpp"
#include "world/world_impl.hpp"
#include <cstring>

namespace tumble {

std::size_t joint_group_size()
{
  return sizeof(JointGroup);
}

namespace {

// Whether the inertia of a body changes in world space when it turns.
bool has_turning_inertia(const BodyRecord &body)
{
  // Axis locks live in world space, so the inertia of a body with locked rotation must not turn with it.
  if (body.has_locked_rotation()) {
    return false;
  }

  const Symmetric3 &inv = body.inv_inertia;
  const f32 tolerance = 1e-3f * (inv.xx + inv.yy + inv.zz);
  const f32 off_diagonal = std::fabs(inv.xy) + std::fabs(inv.xz) + std::fabs(inv.yz);
  return std::fabs(inv.xx - inv.yy) > tolerance || std::fabs(inv.yy - inv.zz) > tolerance || off_diagonal > tolerance;
}

// One bit for each lane that uses an option.
struct JointOptionBits {
  u32 limits = 0;
  u32 springs = 0;
  u32 cones = 0;
  u32 twist_limits = 0;
  u32 rods = 0;
};

void load_impulses(JointGroup &group, i32 i, const JointRecord &joint)
{
  set_lane(group.linear_impulse, i, joint.linear_impulse);
  set_lane(group.angular_impulse, i, joint.angular_impulse);
  lane(group.lower_impulse, i) = joint.lower_impulse;
  lane(group.upper_impulse, i) = joint.upper_impulse;
  lane(group.motor_impulse, i) = joint.motor_impulse;
  lane(group.spring_impulse, i) = joint.spring_impulse;
  lane(group.cone_impulse, i) = joint.cone_impulse;
  lane(group.twist_lower_impulse, i) = joint.twist_lower_impulse;
  lane(group.twist_upper_impulse, i) = joint.twist_upper_impulse;
  lane(group.angle, i) = joint.angle;
}

void load_options(JointGroup &group, i32 i, const JointRecord &joint, f32 substep, JointOptionBits &bits)
{
  const u32 bit = 1u << i;
  const bool is_rod = joint.type == JointType::distance && joint.limits && joint.limits->min == joint.limits->max;
  if (is_rod) {
    // A rod leaves nothing to drive.
    bits.rods |= bit;
    lane(group.rod_length, i) = joint.limits->min;
    return;
  }

  if (joint.limits) {
    bits.limits |= bit;
    lane(group.min_value, i) = joint.limits->min;
    lane(group.max_value, i) = joint.limits->max;
  }
  if (joint.motor) {
    group.any_motor = true;
    lane(group.motor_speed, i) = joint.motor->speed;
    lane(group.max_motor_impulse, i) = joint.motor->max_force * substep;
  }
  if (joint.spring) {
    const Softness softness = Softness::spring(joint.spring->frequency, joint.spring->damping, substep);
    bits.springs |= bit;
    lane(group.spring_bias_rate, i) = softness.bias_rate;
    lane(group.spring_mass_scale, i) = softness.mass_scale;
    lane(group.spring_impulse_scale, i) = softness.impulse_scale;
    lane(group.spring_target, i) = joint.spring->target;
  }
  if (joint.cone_limit) {
    bits.cones |= bit;
    lane(group.cone_limit, i) = *joint.cone_limit;
  }
  if (joint.twist_limit) {
    bits.twist_limits |= bit;
    lane(group.min_twist, i) = joint.twist_limit->min;
    lane(group.max_twist, i) = joint.twist_limit->max;
  }
}

} // namespace

void prepare_joints(WorldImpl &world, std::span<const i32> joints, JointGroup &group, const StepContext &context)
{
  static const BodyRecord world_body;
  std::memset(static_cast<void *>(&group), 0, sizeof group);
  group.lane_count = i32(joints.size());
  group.type = world.joints[joints[0]].type;

  const Quatx8 identity{Vec3x8::zero(), Float8(1.0f)};
  Quatx8 rotation_a = identity;
  Quatx8 rotation_b = identity;
  Quatx8 local_frame_a = identity;
  Quatx8 local_frame_b = identity;
  Vec3x8 local_arm_a = Vec3x8::zero();
  Vec3x8 local_arm_b = Vec3x8::zero();
  Vec3x8 center_a = Vec3x8::zero();
  Vec3x8 center_b = Vec3x8::zero();
  u32 turning_a = 0;
  u32 turning_b = 0;
  JointOptionBits options;
  for (i32 i = 0; i < group.lane_count; i++) {
    JointRecord &joint = world.joints[joints[i]];
    const BodyRecord &a = world.bodies[joint.body_a];
    const BodyRecord &b = joint.body_b >= 0 ? world.bodies[joint.body_b] : world_body;
    group.joints[i] = &joint;
    group.state_a[i] = a.state;
    group.state_b[i] = b.state;
    group.dynamic_a |= i32(a.is_dynamic()) << i;
    group.dynamic_b |= i32(b.is_dynamic()) << i;
    set_lane(group.inv_mass_a, i, a.inv_mass);
    set_lane(group.inv_mass_b, i, b.inv_mass);
    set_lane(group.start_inv_inertia_a, i, a.inv_inertia);
    set_lane(group.start_inv_inertia_b, i, b.inv_inertia);
    turning_a |= u32(has_turning_inertia(a)) << i;
    turning_b |= u32(has_turning_inertia(b)) << i;
    set_lane(rotation_a, i, a.rotation);
    set_lane(rotation_b, i, b.rotation);
    set_lane(local_frame_a, i, joint.local_frame_a);
    set_lane(local_frame_b, i, joint.local_frame_b);
    set_lane(local_arm_a, i, joint.local_anchor_a - a.local_center);
    set_lane(local_arm_b, i, joint.local_anchor_b - b.local_center);
    set_lane(center_a, i, a.center_of_mass);
    set_lane(center_b, i, b.center_of_mass);
    load_impulses(group, i, joint);
    load_options(group, i, joint, context.substep, options);
  }

  group.any_turning_inertia = (turning_a | turning_b) != 0;
  group.inertia_turns_a = mask_of(turning_a);
  group.inertia_turns_b = mask_of(turning_b);
  group.any_limits = options.limits != 0;
  group.has_limits = mask_of(options.limits);
  group.any_spring = options.springs != 0;
  group.has_spring = mask_of(options.springs);
  group.any_cone = options.cones != 0;
  group.has_cone = mask_of(options.cones);
  group.any_twist_limit = options.twist_limits != 0;
  group.has_twist_limit = mask_of(options.twist_limits);
  group.any_rod = options.rods != 0;
  group.has_rod = mask_of(options.rods);

  group.inv_inertia_a = group.start_inv_inertia_a;
  group.inv_inertia_b = group.start_inv_inertia_b;
  group.start_arm_a = rotate(rotation_a, local_arm_a);
  group.start_arm_b = rotate(rotation_b, local_arm_b);
  group.start_offset = center_b - center_a;
  group.start_frame_a = rotation_a * local_frame_a;
  group.start_frame_b = rotation_b * local_frame_b;
}

namespace {

// These compute the effective masses of a group and apply the impulses of the previous substep.
TUMBLE_INLINE void warm_start_fixed(JointBodies &bodies)
{
  JointGroup &group = bodies.group;
  update_point_mass(bodies);
  group.turn_mass = inverse(group.inv_inertia_a + group.inv_inertia_b);
  const Vec3x8 linear = group.linear_impulse;
  const Vec3x8 angular = group.angular_impulse;
  bodies.apply(linear, cross(bodies.arm_a, linear) + angular, cross(bodies.arm_b, linear) + angular);
}

TUMBLE_INLINE void warm_start_ball(JointBodies &bodies)
{
  JointGroup &group = bodies.group;
  update_point_mass(bodies);
  Vec3x8 angular = Vec3x8::zero();
  if (group.any_cone || group.any_twist_limit) {
    const Quatx8 frame_a = bodies.frame_a();
    const Vec3x8 x_a = axis_x(frame_a);
    const Vec3x8 x_b = axis_x(bodies.frame_b());
    const Vec3x8 cone = cone_axis(x_a, axis_y(frame_a), x_b);
    const Vec3x8 twist = twist_axis(x_a, x_b);
    const Symmetric3x8 inv_inertia = group.inv_inertia_a + group.inv_inertia_b;
    group.cone_mass = invert(dot(cone, inv_inertia * cone));
    group.twist_mass = invert(dot(twist, inv_inertia * twist));
    const Float8 twist_impulse = group.twist_lower_impulse - group.twist_upper_impulse;
    angular = nmadd(cone, group.cone_impulse, twist * twist_impulse);
  }
  const Vec3x8 linear = group.linear_impulse;
  bodies.apply(linear, cross(bodies.arm_a, linear) + angular, cross(bodies.arm_b, linear) + angular);
}

TUMBLE_INLINE void warm_start_hinge(JointBodies &bodies)
{
  JointGroup &group = bodies.group;
  update_point_mass(bodies);
  const Quatx8 frame_a = bodies.frame_a();
  const Vec3x8 x = axis_x(frame_a);
  const Vec3x8 y = axis_y(frame_a);
  const Vec3x8 z = axis_z(frame_a);
  const Symmetric3x8 inv_inertia = group.inv_inertia_a + group.inv_inertia_b;
  const Vec3x8 spin_y = inv_inertia * y;
  set_pair_mass(group, dot(y, spin_y), dot(z, spin_y), dot(z, inv_inertia * z));
  group.axial_mass = invert(dot(x, inv_inertia * x));

  const Vec3x8 linear = group.linear_impulse;
  const Vec3x8 angular = madd(y, group.angular_impulse.y, madd(z, group.angular_impulse.z, x * group.axial_impulse()));
  bodies.apply(linear, cross(bodies.arm_a, linear) + angular, cross(bodies.arm_b, linear) + angular);
}

TUMBLE_INLINE void warm_start_slider(JointBodies &bodies)
{
  JointGroup &group = bodies.group;
  const Quatx8 frame_a = bodies.frame_a();
  const Vec3x8 x = axis_x(frame_a);
  const Vec3x8 y = axis_y(frame_a);
  const Vec3x8 z = axis_z(frame_a);
  const JointRow row_x = bodies.slider_row(x);
  const JointRow row_y = bodies.slider_row(y);
  const JointRow row_z = bodies.slider_row(z);
  set_pair_mass(group, bodies.inv_mass(row_y, row_y), bodies.inv_mass(row_y, row_z), bodies.inv_mass(row_z, row_z));
  group.axial_mass = invert(bodies.inv_mass(row_x, row_x));
  group.turn_mass = inverse(group.inv_inertia_a + group.inv_inertia_b);

  const Vec3x8 linear = madd(y, group.linear_impulse.y, madd(z, group.linear_impulse.z, x * group.axial_impulse()));
  const Vec3x8 angular = group.angular_impulse;
  bodies.apply(linear, cross(bodies.gap + bodies.arm_a, linear) + angular, cross(bodies.arm_b, linear) + angular);
}

TUMBLE_INLINE void warm_start_distance(JointBodies &bodies)
{
  JointGroup &group = bodies.group;
  const JointRow row = bodies.distance_row();
  group.axial_mass = invert(bodies.inv_mass(row, row));
  bodies.apply(row, group.axial_impulse() + group.linear_impulse.x);
}

} // namespace

void warm_start_joints(JointGroup *groups, i32 count, BodyState *states, f32 substep)
{
  for (JointGroup &group : std::span(groups, static_cast<std::size_t>(count))) {
    JointBodies bodies(group, states);
    update_inertia(bodies, substep);
    switch (group.type) {
    case JointType::fixed:
      warm_start_fixed(bodies);
      break;
    case JointType::ball:
      warm_start_ball(bodies);
      break;
    case JointType::hinge:
      warm_start_hinge(bodies);
      break;
    case JointType::slider:
      warm_start_slider(bodies);
      break;
    case JointType::distance:
      warm_start_distance(bodies);
      break;
    }
    bodies.store(states);
  }
}

void finish_joints(JointGroup *groups, i32 count, BodyState *states, const StepContext &context)
{
  for (JointGroup &group : std::span(groups, static_cast<std::size_t>(count))) {
    const JointBodies bodies(group, states);
    const Quatx8 frame_a = bodies.frame_a();
    const Quatx8 frame_b = bodies.frame_b();
    const Vec3x8 x = axis_x(frame_a);
    const Vec3x8 y = axis_y(frame_a);
    const Vec3x8 z = axis_z(frame_a);
    const Float8 axial = group.axial_impulse();
    Vec3x8 linear = group.linear_impulse;
    Vec3x8 angular = Vec3x8::zero();
    switch (group.type) {
    case JointType::fixed:
      angular = group.angular_impulse;
      break;
    case JointType::ball:
      if (group.any_cone || group.any_twist_limit) {
        const Vec3x8 x_b = axis_x(frame_b);
        const Float8 twist_impulse = group.twist_lower_impulse - group.twist_upper_impulse;
        angular = nmadd(cone_axis(x, y, x_b), group.cone_impulse, twist_axis(x, x_b) * twist_impulse);
      }
      break;
    case JointType::hinge:
      angular = madd(y, group.angular_impulse.y, madd(z, group.angular_impulse.z, x * axial));
      group.angle = unwrap(twist_angle(frame_a, frame_b), group.angle);
      break;
    case JointType::slider:
      linear = madd(y, group.linear_impulse.y, madd(z, group.linear_impulse.z, x * axial));
      angular = group.angular_impulse;
      break;
    case JointType::distance:
      linear = bodies.distance_axis() * (axial + group.linear_impulse.x);
      break;
    }

    for (i32 i = 0; i < group.lane_count; i++) {
      JointRecord &joint = *group.joints[i];
      joint.linear_impulse = get_lane(group.linear_impulse, i);
      joint.angular_impulse = get_lane(group.angular_impulse, i);
      joint.lower_impulse = lane(group.lower_impulse, i);
      joint.upper_impulse = lane(group.upper_impulse, i);
      joint.motor_impulse = lane(group.motor_impulse, i);
      joint.spring_impulse = lane(group.spring_impulse, i);
      joint.cone_impulse = lane(group.cone_impulse, i);
      joint.twist_lower_impulse = lane(group.twist_lower_impulse, i);
      joint.twist_upper_impulse = lane(group.twist_upper_impulse, i);
      joint.angle = lane(group.angle, i);
      joint.reaction_impulse = get_lane(linear, i);
      joint.reaction_angular_impulse = get_lane(angular, i);
      joint.inv_substep = context.inv_substep;
    }
  }
}

} // namespace tumble
