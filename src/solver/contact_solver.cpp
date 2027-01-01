#include "solver/wide_state.hpp"
#include "world/world_impl.hpp"
#include <cstring>

// Every manifold has one normal constraint per point, one two-dimensional friction constraint at the centre of the
// points, limited by the true friction cone, and one twist friction constraint around the normal, whose limit follows
// from the lever arms of the points.
namespace tumble {
namespace {

struct PointRow {
  // Lever arm x normal.
  Vec3x8 torque_a;
  Vec3x8 torque_b;
  // Inverse inertia * the above.
  Vec3x8 spin_a;
  Vec3x8 spin_b;
  Float8 mass;
  Float8 separation;
  Float8 impulse;
  Float8 peak_impulse;
  // Closing speed at the start of the step.
  Float8 approach_speed;
  // For twist friction.
  Float8 lever;
};

} // namespace

struct alignas(64) ContactGroup {
  // Indices of the body states.
  i32 state_a[8];
  i32 state_b[8];
  // Bits of the lanes whose body is dynamic.
  i32 dynamic_a;
  i32 dynamic_b;
  // The most that any lane has.
  i32 point_count;
  bool any_restitution;
  // Unit vectors: normal from A to B, and two tangents.
  Vec3x8 normal;
  Vec3x8 tangent_1;
  Vec3x8 tangent_2;
  Vec3x8 inv_mass_a;
  Vec3x8 inv_mass_b;
  Symmetric3x8 inv_inertia_a;
  Symmetric3x8 inv_inertia_b;
  // From the centres of mass to the centre of the points.
  Vec3x8 friction_arm_a;
  Vec3x8 friction_arm_b;
  Float8 friction;
  Float8 restitution;
  Float8 slop;
  // The symmetric 2 x 2 effective mass of friction.
  Float8 friction_mass_11;
  Float8 friction_mass_12;
  Float8 friction_mass_22;
  Float8 twist_mass;
  // Accumulated impulses.
  Float8 friction_1;
  Float8 friction_2;
  Float8 twist;
  // Must come last, because only the rows in use are initialized.
  PointRow rows[4];
};

std::size_t contact_group_size()
{
  return sizeof(ContactGroup);
}

namespace {

// What the preparation reads from the world but the solver doesn't need.
struct ManifoldLanes {
  Vec3x8 arm_a[4];
  Vec3x8 arm_b[4];
  Velocity8 velocity_a;
  Velocity8 velocity_b;
  // World space.
  Vec3x8 friction;
  // 1 for points that exist, else 0.
  Float8 is_used[4];
  Float8 inv_point_count;
  // Mean lever arm of a pressed area relative to that of its corners.
  Float8 patch_scale;
  Float8 min_lever;
};

// For a line, a triangle and a square under even pressure, by number of corners.
constexpr f32 patch_scales[5] = {0, 1, 0.5f, 0.42f, 0.54f};

// Scatters the scalar data into lanes. All arithmetic happens afterwards, eight at a time.
TUMBLE_INLINE void load_manifold(
  const WorldImpl &world,
  ManifoldRef ref,
  i32 i,
  ContactGroup &group,
  ManifoldLanes &lanes)
{
  const ContactRecord &contact = world.contacts[ref.contact];
  const Manifold &manifold = contact.manifold(ref.slot);
  const BodyRecord &a = world.bodies[contact.body_a];
  const BodyRecord &b = world.bodies[contact.body_b];
  group.state_a[i] = a.state;
  group.state_b[i] = b.state;
  group.dynamic_a |= i32(a.is_dynamic()) << i;
  group.dynamic_b |= i32(b.is_dynamic()) << i;
  set_lane(group.inv_mass_a, i, a.inv_mass);
  set_lane(group.inv_mass_b, i, b.inv_mass);
  set_lane(group.inv_inertia_a, i, a.inv_inertia);
  set_lane(group.inv_inertia_b, i, b.inv_inertia);
  if (a.state) {
    set_lane(lanes.velocity_a.linear, i, a.linear_velocity);
    set_lane(lanes.velocity_a.angular, i, a.angular_velocity);
  }
  if (b.state) {
    set_lane(lanes.velocity_b.linear, i, b.linear_velocity);
    set_lane(lanes.velocity_b.angular, i, b.angular_velocity);
  }

  set_lane(group.normal, i, manifold.normal);
  set_lane(lanes.friction, i, manifold.friction);
  lane(group.twist, i) = manifold.twist;
  lane(group.friction, i) = contact.friction;
  lane(group.restitution, i) = contact.restitution;
  lane(group.slop, i) = contact.slop;
  group.any_restitution |= contact.restitution > 0;

  lane(lanes.inv_point_count, i) = 1.0f / f32(manifold.count);
  lane(lanes.patch_scale, i) = patch_scales[manifold.count];
  if (manifold.count == 1) {
    // One point has no lever arm, but real contacts flatten a little.
    lane(lanes.min_lever, i) = contact.slop;
  }
  for (i32 k = 0; k < manifold.count; k++) {
    const ManifoldPoint &point = manifold.points[k];
    set_lane(lanes.arm_a[k], i, point.arm_a);
    set_lane(lanes.arm_b[k], i, point.arm_b);
    lane(lanes.is_used[k], i) = 1;
    lane(group.rows[k].separation, i) = point.separation;
    lane(group.rows[k].impulse, i) = point.impulse;
  }
}

TUMBLE_INLINE void prepare_tangents(ContactGroup &group, const ManifoldLanes &lanes)
{
  // Duff et al., "Building an Orthonormal Basis, Revisited".
  const Vec3x8 normal = group.normal;
  const Float8 one(1.0f);
  const Float8 sign = select(normal.z < Float8::zero(), Float8(-1.0f), one);
  const Float8 k = Float8(-1.0f) / (sign + normal.z);
  group.tangent_1 = {madd(sign * normal.x, normal.x * k, one), sign * normal.x * normal.y * k, -(sign * normal.x)};
  group.tangent_2 = cross(normal, group.tangent_1);
  group.friction_1 = dot(lanes.friction, group.tangent_1);
  group.friction_2 = dot(lanes.friction, group.tangent_2);
}

TUMBLE_INLINE void prepare_rows(ContactGroup &group, const ManifoldLanes &lanes)
{
  const Float8 zero = Float8::zero();
  const Vec3x8 normal = group.normal;
  Vec3x8 arm_sum_a = Vec3x8::zero();
  Vec3x8 arm_sum_b = Vec3x8::zero();
  for (i32 i = 0; i < group.point_count; i++) {
    arm_sum_a = arm_sum_a + lanes.arm_a[i];
    arm_sum_b = arm_sum_b + lanes.arm_b[i];
  }
  group.friction_arm_a = arm_sum_a * lanes.inv_point_count;
  group.friction_arm_b = arm_sum_b * lanes.inv_point_count;

  const Vec3x8 velocity = lanes.velocity_b.linear - lanes.velocity_a.linear;
  const Float8 linear_inv_mass = dot(mul(normal, group.inv_mass_a + group.inv_mass_b), normal);
  for (i32 i = 0; i < group.point_count; i++) {
    PointRow &row = group.rows[i];
    const Float8 is_used = lanes.is_used[i];
    row.torque_a = cross(lanes.arm_a[i], normal);
    row.torque_b = cross(lanes.arm_b[i], normal);
    row.spin_a = group.inv_inertia_a * row.torque_a;
    row.spin_b = group.inv_inertia_b * row.torque_b;
    const Float8 inv_mass = linear_inv_mass + dot(row.torque_a, row.spin_a) + dot(row.torque_b, row.spin_b);
    row.mass = select(is_used * inv_mass > zero, Float8(1.0f) / max(inv_mass, Float8(1e-30f)), zero);
    // Keep the unused points of shorter manifolds out of reach.
    row.separation = select(is_used > zero, row.separation, Float8(1e6f));
    const Float8 speed = dot(velocity, normal) + dot(lanes.velocity_b.angular, row.torque_b) -
      dot(lanes.velocity_a.angular, row.torque_a);
    row.approach_speed = -speed * is_used;
    const Vec3x8 from_center = lanes.arm_a[i] - group.friction_arm_a;
    row.lever = sqrt(dot(from_center, from_center)) * is_used * lanes.patch_scale + lanes.min_lever;
  }
}

TUMBLE_INLINE void prepare_friction(ContactGroup &group)
{
  const Float8 zero = Float8::zero();
  const Float8 one(1.0f);
  const Vec3x8 torque_a1 = cross(group.friction_arm_a, group.tangent_1);
  const Vec3x8 torque_a2 = cross(group.friction_arm_a, group.tangent_2);
  const Vec3x8 torque_b1 = cross(group.friction_arm_b, group.tangent_1);
  const Vec3x8 torque_b2 = cross(group.friction_arm_b, group.tangent_2);
  const Vec3x8 spin_a1 = group.inv_inertia_a * torque_a1;
  const Vec3x8 spin_b1 = group.inv_inertia_b * torque_b1;
  const Vec3x8 spin_a2 = group.inv_inertia_a * torque_a2;
  const Vec3x8 spin_b2 = group.inv_inertia_b * torque_b2;

  const Vec3x8 inv_mass = group.inv_mass_a + group.inv_mass_b;
  const Vec3x8 weighted_1 = mul(group.tangent_1, inv_mass);
  const Vec3x8 weighted_2 = mul(group.tangent_2, inv_mass);
  const Float8 k11 = dot(weighted_1, group.tangent_1) + dot(torque_a1, spin_a1) + dot(torque_b1, spin_b1);
  const Float8 k22 = dot(weighted_2, group.tangent_2) + dot(torque_a2, spin_a2) + dot(torque_b2, spin_b2);
  const Float8 k12 = dot(weighted_1, group.tangent_2) + dot(torque_a1, spin_a2) + dot(torque_b1, spin_b2);
  const Float8 determinant = msub(k11, k22, k12 * k12);
  const Float8 is_regular = determinant > Float8(1e-12f) * k11 * k22;
  const Float8 inv_determinant = select(is_regular, one / max(determinant, Float8(1e-37f)), zero);
  group.friction_mass_11 = k22 * inv_determinant;
  group.friction_mass_22 = k11 * inv_determinant;
  group.friction_mass_12 = -(k12 * inv_determinant);

  const Vec3x8 normal = group.normal;
  const Float8 twist_inv_mass = dot(normal, group.inv_inertia_a * normal) + dot(normal, group.inv_inertia_b * normal);
  group.twist_mass = select(twist_inv_mass > zero, one / max(twist_inv_mass, Float8(1e-30f)), zero);
}

} // namespace

bool prepare_contacts(const WorldImpl &world, std::span<const ManifoldRef> manifolds, ContactGroup &group)
{
  i32 point_count = 0;
  for (const ManifoldRef &ref : manifolds) {
    point_count = std::max(point_count, world.contacts[ref.contact].manifold(ref.slot).count);
  }

  // Leave the rows that aren't needed alone.
  const std::size_t rows_size = sizeof(PointRow) * static_cast<std::size_t>(point_count);
  std::memset(static_cast<void *>(&group), 0, offsetof(ContactGroup, rows) + rows_size);
  group.point_count = point_count;
  ManifoldLanes lanes;
  std::memset(static_cast<void *>(&lanes), 0, sizeof lanes);
  for (std::size_t i = 0; i < manifolds.size(); i++) {
    load_manifold(world, manifolds[i], i32(i), group, lanes);
  }

  prepare_tangents(group, lanes);
  prepare_rows(group, lanes);
  prepare_friction(group);
  return group.any_restitution;
}

namespace {

// The velocities of the bodies of a group while it is being solved.
struct ContactBodies {
  Velocity8 a;
  Velocity8 b;

  TUMBLE_INLINE ContactBodies(const ContactGroup &group, const BodyState *states)
      : a(gather_velocity(states, group.state_a)), b(gather_velocity(states, group.state_b))
  {
  }

  TUMBLE_INLINE void store(const ContactGroup &group, BodyState *states) const
  {
    scatter_velocity(states, group.state_a, group.dynamic_a, a);
    scatter_velocity(states, group.state_b, group.dynamic_b, b);
  }

  TUMBLE_INLINE Float8 normal_speed(const ContactGroup &group, const PointRow &row) const
  {
    return dot(b.linear - a.linear, group.normal) + dot(b.angular, row.torque_b) - dot(a.angular, row.torque_a);
  }

  TUMBLE_INLINE void apply_normal(const ContactGroup &group, const PointRow &row, Float8 impulse)
  {
    const Vec3x8 linear = group.normal * impulse;
    a.linear = a.linear - mul(linear, group.inv_mass_a);
    b.linear = b.linear + mul(linear, group.inv_mass_b);
    a.angular = nmadd(row.spin_a, impulse, a.angular);
    b.angular = madd(row.spin_b, impulse, b.angular);
  }

  TUMBLE_INLINE void apply(
    const ContactGroup &group,
    const Vec3x8 &linear,
    const Vec3x8 &angular_a,
    const Vec3x8 &angular_b)
  {
    a.linear = a.linear - mul(linear, group.inv_mass_a);
    b.linear = b.linear + mul(linear, group.inv_mass_b);
    a.angular = a.angular - group.inv_inertia_a * angular_a;
    b.angular = b.angular + group.inv_inertia_b * angular_b;
  }
};

// Friction at the centre of the points, limited by the normal impulses.
TUMBLE_INLINE void solve_friction(ContactGroup &group, ContactBodies &bodies)
{
  Float8 normal_impulse = Float8::zero();
  Float8 max_twist = Float8::zero();
  for (i32 i = 0; i < group.point_count; i++) {
    normal_impulse = normal_impulse + group.rows[i].impulse;
    max_twist = madd(group.rows[i].impulse, group.rows[i].lever, max_twist);
  }

  const Vec3x8 velocity = bodies.b.linear + cross(bodies.b.angular, group.friction_arm_b) - bodies.a.linear -
    cross(bodies.a.angular, group.friction_arm_a);
  const Float8 speed_1 = dot(velocity, group.tangent_1);
  const Float8 speed_2 = dot(velocity, group.tangent_2);
  Float8 friction_1 = group.friction_1 - madd(group.friction_mass_11, speed_1, group.friction_mass_12 * speed_2);
  Float8 friction_2 = group.friction_2 - madd(group.friction_mass_12, speed_1, group.friction_mass_22 * speed_2);
  const Float8 limit = group.friction * normal_impulse;
  const Float8 squared_size = madd(friction_1, friction_1, friction_2 * friction_2);
  const Float8 scale = select(
    squared_size > limit * limit,
    limit / sqrt(max(squared_size, Float8(1e-30f))),
    Float8(1.0f));
  friction_1 = friction_1 * scale;
  friction_2 = friction_2 * scale;
  const Vec3x8 linear = madd(
    group.tangent_1,
    friction_1 - group.friction_1,
    group.tangent_2 * (friction_2 - group.friction_2));
  group.friction_1 = friction_1;
  group.friction_2 = friction_2;

  const Float8 spin = dot(bodies.b.angular - bodies.a.angular, group.normal);
  const Float8 twist_limit = group.friction * max_twist;
  const Float8 twist = max(-twist_limit, min(twist_limit, nmadd(group.twist_mass, spin, group.twist)));
  const Vec3x8 angular = group.normal * (twist - group.twist);
  group.twist = twist;
  bodies
    .apply(group, linear, cross(group.friction_arm_a, linear) + angular, cross(group.friction_arm_b, linear) + angular);
}

} // namespace

void warm_start_contacts(const ContactGroup *groups, i32 count, BodyState *states)
{
  for (const ContactGroup &group : std::span(groups, static_cast<std::size_t>(count))) {
    ContactBodies bodies(group, states);
    const Vec3x8 friction = madd(group.tangent_1, group.friction_1, group.tangent_2 * group.friction_2);
    const Vec3x8 twist = group.normal * group.twist;
    Vec3x8 linear = friction;
    Vec3x8 angular_a = cross(group.friction_arm_a, friction) + twist;
    Vec3x8 angular_b = cross(group.friction_arm_b, friction) + twist;
    for (i32 i = 0; i < group.point_count; i++) {
      const PointRow &row = group.rows[i];
      linear = madd(group.normal, row.impulse, linear);
      angular_a = madd(row.torque_a, row.impulse, angular_a);
      angular_b = madd(row.torque_b, row.impulse, angular_b);
    }
    bodies.apply(group, linear, angular_a, angular_b);
    bodies.store(group, states);
  }
}

void solve_contacts(ContactGroup *groups, i32 count, BodyState *states, const StepContext &context, SolvePass pass)
{
  const bool use_bias = pass == SolvePass::with_bias;
  const Float8 zero = Float8::zero();
  const Float8 one(1.0f);
  const Float8 inv_substep(context.inv_substep);
  const Float8 max_push(-context.max_push_speed);
  const Float8 soft_bias_rate(context.contact_softness.bias_rate);
  const Float8 soft_mass_scale(context.contact_softness.mass_scale);
  const Float8 soft_impulse_scale(context.contact_softness.impulse_scale);
  for (ContactGroup &group : std::span(groups, static_cast<std::size_t>(count))) {
    ContactBodies bodies(group, states);
    const Pose8 pose_a = gather_pose(states, group.state_a);
    const Pose8 pose_b = gather_pose(states, group.state_b);
    const Float8 normal_movement = dot(pose_b.movement - pose_a.movement, group.normal);
    for (i32 i = 0; i < group.point_count; i++) {
      PointRow &row = group.rows[i];
      const Float8 normal_turn = dot(pose_b.turn.v, row.torque_b) - dot(pose_a.turn.v, row.torque_a);
      const Float8 separation = row.separation + normal_movement + Float8(2.0f) * normal_turn;
      const Float8 is_apart = separation > zero;

      // Points that are still apart may close their gap, but not more.
      Float8 bias = select(is_apart, separation * inv_substep, zero);
      Float8 mass_scale = one;
      Float8 impulse_scale = zero;
      if (use_bias) {
        const Float8 push = max(soft_bias_rate * min(separation + group.slop, zero), max_push);
        bias = select(is_apart, bias, push);
        mass_scale = select(is_apart, one, soft_mass_scale);
        impulse_scale = select(is_apart, zero, soft_impulse_scale);
      }

      const Float8 speed = bodies.normal_speed(group, row);
      const Float8 impulse = max(
        zero,
        row.impulse - row.mass * mass_scale * (speed + bias) - impulse_scale * row.impulse);
      bodies.apply_normal(group, row, impulse - row.impulse);
      row.impulse = impulse;
      row.peak_impulse = max(row.peak_impulse, impulse);
    }
    solve_friction(group, bodies);
    bodies.store(group, states);
  }
}

void restitute_contacts(ContactGroup *groups, i32 count, BodyState *states, f32 threshold)
{
  const Float8 zero = Float8::zero();
  for (ContactGroup &group : std::span(groups, static_cast<std::size_t>(count))) {
    if (!group.any_restitution) {
      continue;
    }

    ContactBodies bodies(group, states);
    for (i32 i = 0; i < group.point_count; i++) {
      PointRow &row = group.rows[i];
      const Float8 bounces = (row.approach_speed > Float8(threshold)) & (row.peak_impulse > zero) &
        (group.restitution > zero);
      const Float8 speed = bodies.normal_speed(group, row);
      const Float8 impulse = max(zero, row.impulse - row.mass * (speed - group.restitution * row.approach_speed));
      const Float8 added = select(bounces, impulse - row.impulse, zero);
      row.impulse = row.impulse + added;
      row.peak_impulse = max(row.peak_impulse, row.impulse);
      bodies.apply_normal(group, row, added);
    }
    bodies.store(group, states);
  }
}

void store_contacts(WorldImpl &world, std::span<const ManifoldRef> manifolds, const ContactGroup &group)
{
  const Vec3x8 friction = madd(group.tangent_1, group.friction_1, group.tangent_2 * group.friction_2);
  for (i32 i = 0; i < i32(manifolds.size()); i++) {
    const ManifoldRef ref = manifolds[i];
    Manifold &manifold = world.contacts[ref.contact].manifold(ref.slot);
    manifold.friction = get_lane(friction, i);
    manifold.twist = lane(group.twist, i);
    manifold.approach_speed = 0;
    for (i32 k = 0; k < manifold.count; k++) {
      const PointRow &row = group.rows[k];
      manifold.points[k].impulse = lane(row.impulse, i);
      manifold.points[k].peak_impulse = lane(row.peak_impulse, i);
      manifold.approach_speed = std::max(manifold.approach_speed, lane(row.approach_speed, i));
    }
  }
}

} // namespace tumble
