#include "solver/joint_masses.hpp"
#include <span>

// Position errors, axes and lever arms are computed anew at every visit, so fast swinging joints stay together.
// Effective masses are computed once per substep, and again after moving when a body turns fast.
namespace tumble {
namespace {

// The constraints that joints are made of.
class JointSolver {
public:
  TUMBLE_INLINE JointSolver(JointBodies &bodies, const StepContext &context, SolvePass pass)
      : bodies_(bodies), group_(bodies.group), context_(context),
        softness_(pass == SolvePass::with_bias ? context.joint_softness : Softness::rigid()),
        use_bias_(pass == SolvePass::with_bias)
  {
  }

  TUMBLE_INLINE void solve()
  {
    switch (group_.type) {
    case JointType::fixed:
      solve_orientation(bodies_.frame_a(), bodies_.frame_b());
      solve_point();
      break;
    case JointType::ball:
      solve_ball_limits();
      solve_point();
      break;
    case JointType::hinge:
      solve_hinge_axis();
      solve_point();
      break;
    case JointType::slider:
      solve_slider();
      break;
    case JointType::distance:
      solve_distance();
      break;
    }
  }

private:
  enum class Side : u8 {
    lower,
    upper
  };

  TUMBLE_INLINE Float8 bias_rate() const
  {
    return Float8(softness_.bias_rate);
  }

  TUMBLE_INLINE Float8 mass_scale() const
  {
    return Float8(softness_.mass_scale);
  }

  // Holds the anchors together.
  TUMBLE_INLINE void solve_point()
  {
    const Velocity8 &a = bodies_.velocity_a;
    const Velocity8 &b = bodies_.velocity_b;
    const Vec3x8 velocity = b.linear + cross(b.angular, bodies_.arm_b) - a.linear - cross(a.angular, bodies_.arm_a) +
      push_velocity(bodies_.gap, bias_rate());
    const Vec3x8 impulse = (group_.point_mass * velocity) * Float8(-softness_.mass_scale) -
      group_.linear_impulse * Float8(softness_.impulse_scale);
    group_.linear_impulse = group_.linear_impulse + impulse;
    bodies_.apply(impulse, cross(bodies_.arm_a, impulse), cross(bodies_.arm_b, impulse));
  }

  // Holds all three relative rotations.
  TUMBLE_INLINE void solve_orientation(const Quatx8 &frame_a, const Quatx8 &frame_b)
  {
    const Quatx8 difference = frame_b * conjugate(frame_a);
    const Vec3x8 error = difference.v * select(difference.w < Float8::zero(), Float8(-2.0f), Float8(2.0f));
    const Vec3x8 velocity = bodies_.angular_velocity() + push_velocity(error, bias_rate());
    const Vec3x8 impulse = (group_.turn_mass * velocity) * Float8(-softness_.mass_scale) -
      group_.angular_impulse * Float8(softness_.impulse_scale);
    group_.angular_impulse = group_.angular_impulse + impulse;
    bodies_.apply_angular(impulse);
  }

  struct Pair {
    Float8 first;
    Float8 second;
  };

  // Impulses for two coupled rows from their speeds and accumulated impulses. Updates the latter.
  TUMBLE_INLINE Pair solve_pair(Float8 speed_1, Float8 speed_2, Float8 &accumulated_1, Float8 &accumulated_2) const
  {
    const Float8 impulse_scale(-softness_.impulse_scale);
    const Float8 target_1 = madd(group_.pair_mass_11, speed_1, group_.pair_mass_12 * speed_2);
    const Float8 target_2 = madd(group_.pair_mass_12, speed_1, group_.pair_mass_22 * speed_2);
    const Pair impulses{
      nmadd(mass_scale(), target_1, impulse_scale * accumulated_1),
      nmadd(mass_scale(), target_2, impulse_scale * accumulated_2)};
    accumulated_1 = accumulated_1 + impulses.first;
    accumulated_2 = accumulated_2 + impulses.second;
    return impulses;
  }

  // Keeps `margin`, the distance to a limit, from becoming negative.
  TUMBLE_INLINE void solve_limit(
    Side side,
    Float8 is_active,
    Float8 mass,
    const JointRow &row,
    Float8 margin,
    Float8 &accumulated)
  {
    const Float8 zero = Float8::zero();
    const Float8 one(1.0f);
    const Float8 is_open = margin > zero;
    Float8 bias = select(is_open, margin * Float8(context_.inv_substep), zero);
    Float8 limit_mass_scale = one;
    Float8 limit_impulse_scale = zero;
    if (use_bias_) {
      const Float8 push = max(bias_rate() * margin, Float8(-max_limit_push_speed));
      bias = select(is_open, bias, push);
      limit_mass_scale = select(is_open, one, mass_scale());
      limit_impulse_scale = select(is_open, zero, Float8(softness_.impulse_scale));
    }

    // Positive speed along the row moves away from a lower limit.
    const Float8 sign(side == Side::lower ? 1.0f : -1.0f);
    const Float8 speed = sign * bodies_.speed(row);
    const Float8 corrected = accumulated - limit_mass_scale * mass * (speed + bias) - limit_impulse_scale * accumulated;
    const Float8 total = select(is_active, max(zero, corrected), zero);
    bodies_.apply(row, sign * (total - accumulated));
    accumulated = total;
  }

  // The spring, motor and limits along or around the axis of the joint.
  TUMBLE_INLINE void solve_axial_controls(const JointRow &row, Float8 value)
  {
    if (group_.any_spring) {
      const Float8 bias = group_.spring_bias_rate * (value - group_.spring_target);
      const Float8 impulse = -(group_.spring_mass_scale * group_.axial_mass * (bodies_.speed(row) + bias)) -
        group_.spring_impulse_scale * group_.spring_impulse;
      const Float8 added = select(group_.has_spring, impulse, Float8::zero());
      group_.spring_impulse = group_.spring_impulse + added;
      bodies_.apply(row, added);
    }
    if (group_.any_motor) {
      const Float8 max_impulse = group_.max_motor_impulse;
      const Float8 impulse = group_.motor_impulse - (bodies_.speed(row) - group_.motor_speed) * group_.axial_mass;
      const Float8 total = max(-max_impulse, min(max_impulse, impulse));
      bodies_.apply(row, total - group_.motor_impulse);
      group_.motor_impulse = total;
    }
    if (group_.any_limits) {
      const Float8 above_min = value - group_.min_value;
      const Float8 below_max = group_.max_value - value;
      solve_limit(Side::lower, group_.has_limits, group_.axial_mass, row, above_min, group_.lower_impulse);
      solve_limit(Side::upper, group_.has_limits, group_.axial_mass, row, below_max, group_.upper_impulse);
    }
  }

  TUMBLE_INLINE void solve_ball_limits()
  {
    if (!group_.any_cone && !group_.any_twist_limit) {
      return;
    }

    const Quatx8 frame_a = bodies_.frame_a();
    const Quatx8 frame_b = bodies_.frame_b();
    const Vec3x8 x_a = axis_x(frame_a);
    const Vec3x8 x_b = axis_x(frame_b);
    if (group_.any_twist_limit) {
      const Float8 twist = twist_angle(frame_a, frame_b);
      const JointRow row = JointRow::around(twist_axis(x_a, x_b));
      const Float8 above_min = twist - group_.min_twist;
      const Float8 below_max = group_.max_twist - twist;
      solve_limit(Side::lower, group_.has_twist_limit, group_.twist_mass, row, above_min, group_.twist_lower_impulse);
      solve_limit(Side::upper, group_.has_twist_limit, group_.twist_mass, row, below_max, group_.twist_upper_impulse);
    }
    if (group_.any_cone) {
      const Vec3x8 normal = cross(x_a, x_b);
      const Float8 angle = atan2(sqrt(dot(normal, normal)), dot(x_a, x_b));
      const JointRow row = JointRow::around(cone_axis(x_a, axis_y(frame_a), x_b));
      const Float8 below_max = group_.cone_limit - angle;
      solve_limit(Side::upper, group_.has_cone, group_.cone_mass, row, below_max, group_.cone_impulse);
    }
  }

  // Keeps the axes of both bodies parallel, and controls the rotation around them.
  TUMBLE_INLINE void solve_hinge_axis()
  {
    const Quatx8 frame_a = bodies_.frame_a();
    const Quatx8 frame_b = bodies_.frame_b();
    const Vec3x8 x_a = axis_x(frame_a);
    const Vec3x8 y = axis_y(frame_a);
    const Vec3x8 z = axis_z(frame_a);
    const Vec3x8 x_b = axis_x(frame_b);
    if (group_.has_axial_controls()) {
      const bool needs_angle = group_.any_limits || group_.any_spring;
      const Float8 angle = needs_angle ? unwrap(twist_angle(frame_a, frame_b), group_.angle) : Float8::zero();
      solve_axial_controls(JointRow::around(x_a), angle);
    }

    // The error is cross(x_a, x_b), whose y component in frame A is -dot(x_b, z) and whose z component is dot(x_b, y).
    const Vec3x8 velocity = bodies_.angular_velocity();
    const Float8 speed_y = dot(velocity, y) + push_velocity(-dot(x_b, z), bias_rate());
    const Float8 speed_z = dot(velocity, z) + push_velocity(dot(x_b, y), bias_rate());
    const Pair impulses = solve_pair(speed_y, speed_z, group_.angular_impulse.y, group_.angular_impulse.z);
    bodies_.apply_angular(madd(y, impulses.first, z * impulses.second));
  }

  TUMBLE_INLINE void solve_slider()
  {
    const Quatx8 frame_a = bodies_.frame_a();
    const Vec3x8 x = axis_x(frame_a);
    const Vec3x8 y = axis_y(frame_a);
    const Vec3x8 z = axis_z(frame_a);
    if (group_.has_axial_controls()) {
      solve_axial_controls(bodies_.slider_row(x), dot(bodies_.gap, x));
    }
    solve_orientation(frame_a, bodies_.frame_b());

    const JointRow row_y = bodies_.slider_row(y);
    const JointRow row_z = bodies_.slider_row(z);
    const Float8 speed_y = bodies_.speed(row_y) + push_velocity(dot(bodies_.gap, y), bias_rate());
    const Float8 speed_z = bodies_.speed(row_z) + push_velocity(dot(bodies_.gap, z), bias_rate());
    const Pair impulses = solve_pair(speed_y, speed_z, group_.linear_impulse.y, group_.linear_impulse.z);
    bodies_.apply(
      madd(row_y.linear, impulses.first, row_z.linear * impulses.second),
      madd(row_y.angular_a, impulses.first, row_z.angular_a * impulses.second),
      madd(row_y.angular_b, impulses.first, row_z.angular_b * impulses.second));
  }

  TUMBLE_INLINE void solve_distance()
  {
    const JointRow row = bodies_.distance_row();
    const Float8 length = sqrt(dot(bodies_.gap, bodies_.gap));
    if (group_.any_rod) {
      const Float8 speed = bodies_.speed(row) + push_velocity(length - group_.rod_length, bias_rate());
      const Float8 impulse = -(mass_scale() * group_.axial_mass * speed) -
        Float8(softness_.impulse_scale) * group_.linear_impulse.x;
      const Float8 added = select(group_.has_rod, impulse, Float8::zero());
      group_.linear_impulse.x = group_.linear_impulse.x + added;
      bodies_.apply(row, added);
    }
    solve_axial_controls(row, length);
  }

  JointBodies &bodies_;
  JointGroup &group_;
  const StepContext &context_;
  Softness softness_;
  bool use_bias_;
};

// Whether any body of a group turns so fast that the effective masses are out of date after moving.
TUMBLE_INLINE bool turns_fast(const JointBodies &bodies, f32 substep)
{
  constexpr f32 max_turn = 0.05f;
  const Vec3x8 &spin_a = bodies.velocity_a.angular;
  const Vec3x8 &spin_b = bodies.velocity_b.angular;
  const Float8 squared_turn = max(dot(spin_a, spin_a), dot(spin_b, spin_b)) * Float8(substep * substep);
  return move_mask(squared_turn > Float8(max_turn * max_turn)) != 0;
}

} // namespace

void solve_joints(JointGroup *groups, i32 count, BodyState *states, const StepContext &context, SolvePass pass)
{
  for (JointGroup &group : std::span(groups, static_cast<std::size_t>(count))) {
    JointBodies bodies(group, states);
    const bool holds_point = group.type <= JointType::hinge;
    if (pass == SolvePass::relax && holds_point && turns_fast(bodies, context.substep)) {
      update_inertia(bodies, context.substep);
      update_point_mass(bodies);
    }
    JointSolver(bodies, context, pass).solve();
    bodies.store(states);
  }
}

} // namespace tumble
