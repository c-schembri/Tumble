#pragma once

#include <tumble/joint.hpp>
#include "contacts/manifold.hpp"
#include <algorithm>
#include <memory>

// What a world stores for each of its objects. The order of the members matters: what a loop over many objects reads
// together should share cache lines.
namespace tumble {

struct Symmetric3 {
  f32 xx = 0;
  f32 yy = 0;
  f32 zz = 0;
  f32 xy = 0;
  f32 xz = 0;
  f32 yz = 0;

  Symmetric3() = default;

  explicit Symmetric3(const Mat3 &m) : xx(m.c0.x), yy(m.c1.y), zz(m.c2.z), xy(m.c0.y), xz(m.c0.z), yz(m.c1.z)
  {
  }

  Vec3 operator*(Vec3 v) const
  {
    return {xx * v.x + xy * v.y + xz * v.z, xy * v.x + yy * v.y + yz * v.z, xz * v.x + yz * v.y + zz * v.z};
  }
};

/// What the solver reads and writes for each awake body.
struct alignas(64) BodyState {
  Vec3 linear_velocity{};
  f32 padding_0 = 0;
  Vec3 angular_velocity{};
  f32 padding_1 = 0;
  // Since the start of the step.
  Vec3 movement{};
  f32 padding_2 = 0;
  Quat turn{};
};

static_assert(sizeof(BodyState) == 64);

/// Names one of the two ends of a contact or joint. Every body keeps lists of such ends.
class Link {
public:
  Link() = default;

  Link(i32 item, i32 side) : code_(item * 2 + side)
  {
  }

  explicit operator bool() const
  {
    return code_ >= 0;
  }

  i32 item() const
  {
    return code_ >> 1;
  }

  /// 0 for body A, 1 for body B.
  i32 side() const
  {
    return code_ & 1;
  }

private:
  i32 code_ = -1;
};

/// The part that contacts and joints have in common.
struct BodyPair {
  i32 body_a = -1;
  // -1 for joints that are attached to the world.
  i32 body_b = -1;
  // Neighbours in the lists of the two bodies.
  Link next[2];
  Link previous[2];

  i32 body(i32 side) const
  {
    return side == 0 ? body_a : body_b;
  }
};

struct BodyRecord {
  // The solver reads from here to `colors` while it prepares constraints.
  Vec3 center_of_mass{};
  // Index into the states while awake, else 0.
  i32 state = 0;
  Quat rotation{};
  // Per world axis, zero on locked axes.
  Vec3 inv_mass{};
  BodyType type = BodyType::static_body;
  bool alive = false;
  bool enabled = true;
  bool can_sleep = true;
  bool bullet = false;
  // In world space.
  Symmetric3 inv_inertia;
  // Bit i is set when a constraint of this body has color i.
  u64 colors = 0;

  Vec3 linear_velocity{};
  Vec3 angular_velocity{};
  f32 sleep_time = 0;
  u32 generation = 0;
  i32 first_collider = -1;
  Link first_contact;
  Link first_joint;
  Vec3 force{};
  Vec3 torque{};
  // Centre of mass in body space.
  Vec3 local_center{};
  f32 linear_damping = 0;
  f32 angular_damping = 0;
  f32 gravity_scale = 1;
  // Half the thickness of the thinnest collider.
  f32 thickness = 0;
  // Distance from the centre of mass to the farthest point.
  f32 reach = 0;
  // Whether the inertia differs between axes enough to make a free body tumble.
  bool gyroscopic = false;
  bool has_custom_mass = false;
  bool has_solid_collider = false;
  AxisLock locks;
  // In body space.
  MassProperties mass_properties;
  Mat3 inv_local_inertia;
  UserData user_data{};

  Transform transform() const
  {
    const bool is_centered = local_center == Vec3{};
    return {is_centered ? center_of_mass : center_of_mass - rotate(rotation, local_center), rotation};
  }

  bool is_dynamic() const
  {
    return type == BodyType::dynamic_body;
  }

  bool has_locked_rotation() const
  {
    return locks.angular_x || locks.angular_y || locks.angular_z;
  }

  bool has_locks() const
  {
    return locks.linear_x || locks.linear_y || locks.linear_z || has_locked_rotation();
  }

  Vec3 velocity_at(Vec3 world_point) const
  {
    return linear_velocity + cross(angular_velocity, world_point - center_of_mass);
  }

  /// Call after setting a velocity. The solver never changes velocities along locked axes, so it cannot stop them.
  void stop_locked_axes()
  {
    if (!has_locks()) {
      return;
    }

    const auto unlocked = [](bool is_locked, f32 velocity) {
      return is_locked ? 0 : velocity;
    };
    linear_velocity = {
      unlocked(locks.linear_x, linear_velocity.x),
      unlocked(locks.linear_y, linear_velocity.y),
      unlocked(locks.linear_z, linear_velocity.z)};
    angular_velocity = {
      unlocked(locks.angular_x, angular_velocity.x),
      unlocked(locks.angular_y, angular_velocity.y),
      unlocked(locks.angular_z, angular_velocity.z)};
  }
};

struct ColliderRecord {
  // Only kept up to date while the collider is in a tree.
  Transform world_pose{};
  Aabb bounds;
  // The bounds in the tree, with room to move.
  Aabb fat_bounds;
  i32 body = -1;
  // Leaf in the static or moving tree.
  i32 leaf = -1;
  bool in_static_tree = false;
  // Whether it is waiting for the next pair search.
  bool moved = false;
  bool trigger = false;
  bool queryable = true;
  bool alive = false;
  CollisionFilter filter;
  Material material;
  // Distance from the centre of the shape to its closest surface.
  f32 thickness = 0;
  Shape shape = Shape::sphere(1);
  Transform local_pose{};
  // Neighbours in the list of the body.
  i32 next = -1;
  i32 previous = -1;
  u32 generation = 0;
  UserData user_data{};
};

struct ManifoldPoint {
  // From the centres of mass.
  Vec3 arm_a;
  Vec3 arm_b;
  f32 separation;
  // When the manifold was generated.
  f32 initial_separation;
  // Of the last substep.
  f32 impulse;
  // The largest during the step.
  f32 peak_impulse;
  u32 id;
};

struct Manifold {
  // Unit vector from A to B in world space.
  Vec3 normal;
  i32 count = 0;
  // Impulses at the centre of the points.
  Vec3 friction{};
  f32 twist = 0;
  // Normal speed at the start of the step, positive when closing.
  f32 approach_speed = 0;
  // Place in the constraint graph, -1 when it isn't there.
  i32 color = -1;
  i32 color_index = -1;
  ManifoldPoint points[4];
};

struct MoreManifolds : detail::HookAllocated {
  Manifold items[manifold_limit - 1];
};

struct ContactRecord : BodyPair {
  i32 collider_a = -1;
  i32 collider_b = -1;
  // Index into the awake contacts, -1 while asleep.
  i32 awake_index = -1;
  bool alive = false;
  // Whether one of the colliders is a trigger.
  bool sensor = false;
  bool touching = false;
  // Whether there is at most one point.
  bool single_point = false;
  bool on_surface = false;
  // Whether the poses below are valid.
  bool has_poses = false;
  u8 manifold_slots = 1;
  f32 friction = 0;
  f32 restitution = 0;
  // Points this far apart are still part of the manifolds.
  f32 margin = 0;
  // Penetration that is left alone.
  f32 slop = 0;
  SeparatingAxis last_axis;
  // The poses for which the manifolds were generated.
  Vec3 center_a{};
  Vec3 center_b{};
  Quat rotation_a{};
  Quat rotation_b{};
  // Only surfaces need more than one manifold.
  std::unique_ptr<MoreManifolds> more_manifolds;
  Manifold first_manifold;

  Manifold &manifold(i32 slot)
  {
    return slot == 0 ? first_manifold : more_manifolds->items[slot - 1];
  }

  const Manifold &manifold(i32 slot) const
  {
    return slot == 0 ? first_manifold : more_manifolds->items[slot - 1];
  }

  void combine_materials(const Material &a, const Material &b)
  {
    friction = std::sqrt(a.friction * b.friction);
    restitution = std::max(a.restitution, b.restitution);
  }

  bool has_points() const
  {
    for (i32 slot = 0; slot < manifold_slots; slot++) {
      if (manifold(slot).count > 0) {
        return true;
      }
    }
    return false;
  }
};

constexpr i32 joint_type_count = 5;

struct JointRecord : BodyPair {
  JointType type = JointType::fixed;
  bool alive = false;
  bool collide_connected = false;
  // In the space of each body. The x axis of the frames is the axis of the joint.
  Vec3 local_anchor_a{};
  Vec3 local_anchor_b{};
  Quat local_frame_a{};
  Quat local_frame_b{};
  std::optional<Range> limits;
  std::optional<Range> twist_limit;
  std::optional<Motor> motor;
  std::optional<Spring> spring;
  std::optional<f32> cone_limit;
  // Of a hinge, including full turns.
  f32 angle = 0;

  // Accumulated impulses of one substep. The linear one is in world space, except that the y and z of a slider are
  // along the two axes across it and the x of a distance joint is along its rod.
  Vec3 linear_impulse{};
  Vec3 angular_impulse{};
  f32 lower_impulse = 0;
  f32 upper_impulse = 0;
  f32 motor_impulse = 0;
  f32 spring_impulse = 0;
  f32 cone_impulse = 0;
  f32 twist_lower_impulse = 0;
  f32 twist_upper_impulse = 0;
  // What the joint applied to B in the last substep.
  Vec3 reaction_impulse{};
  Vec3 reaction_angular_impulse{};
  f32 inv_substep = 0;

  // Place in the constraint graph, -1 when it isn't there.
  i32 color = -1;
  i32 color_index = -1;
  i32 awake_index = -1;
  u32 generation = 0;
  UserData user_data{};
};

/// Whether a handle with this index and generation still refers to an object.
template <class Record>
bool is_current(const Array<Record> &records, u32 index, u32 generation)
{
  return index < records.size() && records[index].alive && records[index].generation == generation;
}

/// Adds one end of a contact or joint to the front of the list of its body.
template <class Record>
void add_link(Array<Record> &records, Link link, Link &first)
{
  records[link.item()].next[link.side()] = first;
  records[link.item()].previous[link.side()] = {};
  if (first) {
    records[first.item()].previous[first.side()] = link;
  }
  first = link;
}

template <class Record>
void remove_link(Array<Record> &records, Link link, Link &first)
{
  const Link next = records[link.item()].next[link.side()];
  const Link previous = records[link.item()].previous[link.side()];
  if (next) {
    records[next.item()].previous[next.side()] = previous;
  }
  if (previous) {
    records[previous.item()].next[previous.side()] = next;
  } else {
    first = next;
  }
}

} // namespace tumble
