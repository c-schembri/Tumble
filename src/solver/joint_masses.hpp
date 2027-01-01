#pragma once

#include "solver/joint_bodies.hpp"

// Effective masses of joints.
namespace tumble {

/// The inverse mass felt at the end of a lever arm: -[arm] inv_inertia [arm].
TUMBLE_INLINE Symmetric3x8 inv_mass_at(const Symmetric3x8 &inv_inertia, const Vec3x8 &arm)
{
  const Float8 zero = Float8::zero();
  const Vec3x8 u0 = inv_inertia * Vec3x8(zero, arm.z, -arm.y);
  const Vec3x8 u1 = inv_inertia * Vec3x8(-arm.z, zero, arm.x);
  const Vec3x8 u2 = inv_inertia * Vec3x8(arm.y, -arm.x, zero);
  const Vec3x8 column_0 = cross(u0, arm);
  return {
    column_0.x,
    msub(u1.z, arm.x, u1.x * arm.z),
    msub(u2.x, arm.y, u2.y * arm.x),
    column_0.y,
    column_0.z,
    msub(u1.x, arm.y, u1.y * arm.x)};
}

/// (I + s)^-1 from I^-1. Both commute, so the product is symmetric, and immovable axes stay immovable.
TUMBLE_INLINE Symmetric3x8 stiffened(const Symmetric3x8 &inv, Float8 s)
{
  const Float8 one(1.0f);
  const Symmetric3x8 m = inverse(
    Symmetric3x8{madd(s, inv.xx, one), madd(s, inv.yy, one), madd(s, inv.zz, one), s * inv.xy, s * inv.xz, s * inv.yz});
  const Vec3x8 column_0 = m * Vec3x8(inv.xx, inv.xy, inv.xz);
  const Vec3x8 column_1 = m * Vec3x8(inv.xy, inv.yy, inv.yz);
  const Vec3x8 column_2 = m * Vec3x8(inv.xz, inv.yz, inv.zz);
  return {column_0.x, column_1.y, column_2.z, column_1.x, column_2.x, column_2.y};
}

/// A joint force f at the end of a lever arm r acts on a body like a torsion spring of stiffness |f| |r|. A light body
/// under high tension swings on that spring faster than a substep can follow and would gain energy. Beyond the
/// stability limit the spring is therefore integrated implicitly, which amounts to adding h^2 |f| |r| to the inertia.
TUMBLE_INLINE void stabilize(Symmetric3x8 &inv_inertia, const Vec3x8 &arm, Float8 impulse, Float8 substep)
{
  const Float8 limit(0.25f);
  const Float8 spring = substep * impulse * sqrt(dot(arm, arm));
  const Float8 ratio = spring * max(inv_inertia.xx, max(inv_inertia.yy, inv_inertia.zz));
  const Float8 is_unstable = ratio > limit;
  if (move_mask(is_unstable) == 0) {
    return;
  }
  const Float8 excess = spring * (Float8(1.0f) - limit / max(ratio, limit));
  inv_inertia = stiffened(inv_inertia, select(is_unstable, excess, Float8::zero()));
}

/// Lets the inertia follow the rotation of the bodies. With a stale one, a long thin body at the end of a whip would
/// gain energy.
TUMBLE_INLINE void update_inertia(const JointBodies &bodies, f32 substep)
{
  JointGroup &group = bodies.group;
  group.inv_inertia_a = group.start_inv_inertia_a;
  group.inv_inertia_b = group.start_inv_inertia_b;
  if (group.any_turning_inertia) {
    const Symmetric3x8 turned_a = rotate(bodies.turn_a, group.start_inv_inertia_a);
    const Symmetric3x8 turned_b = rotate(bodies.turn_b, group.start_inv_inertia_b);
    group.inv_inertia_a = select(group.inertia_turns_a, turned_a, group.start_inv_inertia_a);
    group.inv_inertia_b = select(group.inertia_turns_b, turned_b, group.start_inv_inertia_b);
  }
  const Float8 impulse = sqrt(dot(group.linear_impulse, group.linear_impulse));
  stabilize(group.inv_inertia_a, bodies.arm_a, impulse, Float8(substep));
  stabilize(group.inv_inertia_b, bodies.arm_b, impulse, Float8(substep));
}

TUMBLE_INLINE void update_point_mass(const JointBodies &bodies)
{
  JointGroup &group = bodies.group;
  Symmetric3x8 inv_mass = inv_mass_at(group.inv_inertia_a, bodies.arm_a) +
    inv_mass_at(group.inv_inertia_b, bodies.arm_b);
  const Vec3x8 linear = group.inv_mass_a + group.inv_mass_b;
  inv_mass.xx = inv_mass.xx + linear.x;
  inv_mass.yy = inv_mass.yy + linear.y;
  inv_mass.zz = inv_mass.zz + linear.z;
  group.point_mass = inverse(inv_mass);
}

/// Inverts the symmetric 2 x 2 matrix of two coupled rows.
TUMBLE_INLINE void set_pair_mass(JointGroup &group, Float8 k11, Float8 k12, Float8 k22)
{
  const Float8 inv_determinant = invert(msub(k11, k22, k12 * k12));
  group.pair_mass_11 = k22 * inv_determinant;
  group.pair_mass_12 = -(k12 * inv_determinant);
  group.pair_mass_22 = k11 * inv_determinant;
}

} // namespace tumble
