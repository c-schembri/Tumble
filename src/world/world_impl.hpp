#pragma once

#include <tumble/world.hpp>
#include "core/job_pool.hpp"
#include "core/tree.hpp"
#include "solver/solver.hpp"
#include "world/constraint_graph.hpp"
#include "world/pair_map.hpp"
#include "world/records.hpp"

namespace tumble {

/// What the narrow phase found out about a contact.
enum class ContactChange : u8 {
  none,
  manifolds_changed,
  separated,
  touch_changed
};

/// What moving a body to the end of a step led to.
enum class BodyPlacement : u8 {
  within_bounds,
  left_bounds,
  /// The body must still be swept against other moving bodies.
  unswept
};

/// The state of a World. Bodies, colliders, contacts and joints are named by their index here; what the methods take as
/// an index must be alive.
struct WorldImpl : detail::HookAllocated {
  explicit WorldImpl(const WorldOptions &world_options);

  WorldOptions options;
  JobPool jobs;

  // Dead records are reused. Their indices are in the free lists.
  Array<BodyRecord> bodies;
  Array<ColliderRecord> colliders;
  Array<ContactRecord> contacts;
  Array<JointRecord> joints;
  Array<i32> free_bodies;
  Array<i32> free_colliders;
  Array<i32> free_contacts;
  Array<i32> free_joints;

  // The state of awake_bodies[i] is states[i + 1]. Entry 0 stands for everything immovable.
  Array<i32> awake_bodies;
  Array<i32> awake_contacts;
  Array<i32> awake_joints;
  Array<BodyState> states;
  Color colors[color_count + 1];

  Tree static_tree;
  Tree moving_tree;
  PairMap pairs;
  // Colliders whose fat bounds changed since the last pair search.
  Array<i32> moved_colliders;
  detail::Function<bool(const Collider &, const Collider &)> pair_filter;

  Array<Body> bodies_moved;
  Array<Body> bodies_fell_asleep;
  Array<ContactEvent> contacts_began;
  Array<ContactEvent> contacts_ended;
  Array<HitEvent> hits;
  Array<TriggerEvent> triggers_entered;
  Array<TriggerEvent> triggers_exited;
  // What ended because of changes between steps. Reported by the next step.
  Array<ContactEvent> pending_contacts_ended;
  Array<TriggerEvent> pending_triggers_exited;
  Events events;
  StepStats stats;
  u64 step_index = 0;
  bool stepping = false;

  // Scratch memory reused between steps.
  Array<ContactChange> contact_changes;
  Array<BodyPlacement> body_placements;
  Array<Array<std::pair<i32, i32>>> pair_chunks;
  SolverMemory solver_memory;

  // Handles.
  Body body_handle(i32 body) const;
  Collider collider_handle(i32 collider) const;
  Joint joint_handle(i32 joint) const;
  /// Breaks a contract when the handle is not valid or belongs to another world.
  i32 index_of(const Body &body) const;
  /// Each breaks a contract when the handle is not valid.
  static BodyRecord &record_of(const Body &body);
  static ColliderRecord &record_of(const Collider &collider);
  static JointRecord &record_of(const Joint &joint);
  /// Breaks a contract during step().
  void require_idle() const;

  // Each calls visit() for the objects of one body. visit() may destroy the object it is called for.
  template <class Visit>
  void for_each_collider_of(i32 body, Visit &&visit) const;
  /// visit(contact, other body)
  template <class Visit>
  void for_each_contact_of(i32 body, Visit &&visit) const;
  /// visit(joint, other body), where the other body is -1 for the world.
  template <class Visit>
  void for_each_joint_of(i32 body, Visit &&visit) const;

  // Bodies.
  /// `type` takes the place of the one in the options.
  i32 create_body(const BodyOptions &body_options, BodyType type);
  void destroy_body(i32 body);
  void update_mass(i32 body);
  void apply_mass(i32 body, const MassProperties &properties);
  static void update_inertia(BodyRecord &body);
  void set_transform(i32 body, const Transform &pose);
  void set_enabled(i32 body, bool enabled);
  void set_type(i32 body, BodyType type);
  /// Wakes the bodies that touch this one.
  void wake_neighbours(i32 body);
  /// Call before giving a body a velocity.
  void wake_for_motion(i32 body);

  // Colliders.
  i32 add_collider(i32 body, const ColliderOptions &collider_options);
  void remove_collider(i32 collider);
  void destroy_collider(i32 collider);
  Transform world_pose_of(const ColliderRecord &collider) const;
  /// Moves a collider along with its body. Returns whether it left its fat bounds.
  static bool place_collider(ColliderRecord &collider, const BodyRecord &body);
  void add_to_tree(i32 collider);
  void remove_from_tree(i32 collider);
  /// Call after the body of a collider moved.
  void replace_in_tree(i32 collider);
  /// Call after the collider itself changed.
  void renew_in_tree(i32 collider);
  void mark_moved(i32 collider);
  void destroy_contacts_of(i32 collider);
  /// Makes the next step look at every pair of a collider again.
  void refresh_contacts_of(i32 collider);

  // Joints.
  i32 create_joint(JointRecord record, const Body &a, const Body &b, Vec3 anchor_a, Vec3 anchor_b, Vec3 axis);
  void destroy_joint(i32 joint);

  struct JointFrames {
    Transform a;
    Transform b;
  };

  JointFrames frames_of(const JointRecord &joint) const;
  f32 joint_value(const JointRecord &joint) const;
  f32 joint_speed(const JointRecord &joint) const;

  // Contacts.
  bool should_collide(i32 collider_a, i32 collider_b) const;
  void create_contact(i32 collider_a, i32 collider_b);
  void destroy_contact(i32 contact);
  void wake_contact(i32 contact);
  void sleep_contact(i32 contact);
  TriggerEvent trigger_event(const ContactRecord &contact) const;

  // The constraint graph.
  i32 allocate_color(i32 body_a, i32 body_b);
  void release_color(i32 body, i32 color);
  void add_to_graph(i32 contact, i32 slot);
  void remove_from_graph(i32 contact, i32 slot);
  void add_joint_to_graph(i32 joint);
  void remove_joint_from_graph(i32 joint);

  // Sleeping.
  /// Wakes a body and everything that is connected to it through contacts and joints.
  void wake(i32 body);
  void wake_both(const BodyPair &pair);
  void wake_all();
  void add_awake(i32 body);
  void remove_awake(i32 body);
  void sleep_bodies(std::span<const i32> sleepers);
  /// Puts a dynamic body and everything that is connected to it to sleep.
  void sleep_island(i32 body);

  // The phases of a step, in this order.
  void step(f32 seconds);
  void find_pairs();
  void update_contacts();
  void update_graph();
  void solve(const StepContext &context);
  void finish_bodies(f32 seconds);
  void report_contacts();
  void update_sleep();

  /// The part of the way from its current pose to `target`, a pose of its centre of mass, that a body can move before
  /// it hits something.
  f32 free_fraction(i32 body, const Transform &target, bool against_moving) const;
  /// Moves a body along that way as far as it can go.
  void move_until_impact(i32 body, const Transform &target, bool against_moving);

  // Queries.
  bool accepts(i32 collider, const QueryFilter &filter) const;
  /// These visit the colliders of both trees in no particular order. See Tree.
  template <class Visit>
  void query_trees(const Aabb &box, Visit &&visit) const;
  /// visit(collider, max_t)
  template <class Visit>
  void raycast_trees(Vec3 origin, Vec3 direction, Vec3 extent, f32 max_t, Visit &&visit) const;
  ContactInfo contact_info(i32 contact, ContactManifold (&storage)[manifold_limit]) const;
};

inline Transform WorldImpl::world_pose_of(const ColliderRecord &collider) const
{
  const bool is_in_tree = collider.leaf >= 0;
  return is_in_tree ? collider.world_pose : bodies[collider.body].transform() * collider.local_pose;
}

template <class Visit>
void WorldImpl::query_trees(const Aabb &box, Visit &&visit) const
{
  bool goes_on = true;
  const auto visit_until_done = [&](i32 collider) {
    goes_on = visit(collider);
    return goes_on;
  };
  static_tree.expect_queries(1);
  static_tree.query(box, visit_until_done);
  if (goes_on) {
    moving_tree.expect_queries(1);
    moving_tree.query(box, visit_until_done);
  }
}

template <class Visit>
void WorldImpl::raycast_trees(Vec3 origin, Vec3 direction, Vec3 extent, f32 max_t, Visit &&visit) const
{
  const auto visit_within_limit = [&](i32 collider, f32 limit) {
    max_t = visit(collider, limit);
    return max_t;
  };
  static_tree.expect_queries(1);
  static_tree.raycast(origin, direction, extent, max_t, visit_within_limit);
  if (max_t >= 0) {
    moving_tree.expect_queries(1);
    moving_tree.raycast(origin, direction, extent, max_t, visit_within_limit);
  }
}

template <class Visit>
void WorldImpl::for_each_collider_of(i32 body, Visit &&visit) const
{
  i32 collider = bodies[body].first_collider;
  while (collider >= 0) {
    const i32 next = colliders[collider].next;
    visit(collider);
    collider = next;
  }
}

template <class Visit>
void WorldImpl::for_each_contact_of(i32 body, Visit &&visit) const
{
  Link link = bodies[body].first_contact;
  while (link) {
    const ContactRecord &contact = contacts[link.item()];
    const Link next = contact.next[link.side()];
    visit(link.item(), contact.body(1 - link.side()));
    link = next;
  }
}

template <class Visit>
void WorldImpl::for_each_joint_of(i32 body, Visit &&visit) const
{
  Link link = bodies[body].first_joint;
  while (link) {
    const JointRecord &joint = joints[link.item()];
    const Link next = joint.next[link.side()];
    visit(link.item(), joint.body(1 - link.side()));
    link = next;
  }
}

/// Takes an index from a free list, or adds a record. Keeps the generation of a reused record.
template <class Record>
i32 allocate_record(Array<Record> &records, Array<i32> &free_list)
{
  if (free_list.empty()) {
    records.emplace_back();
    return i32(records.size()) - 1;
  }

  const i32 index = free_list.back();
  free_list.pop_back();
  return index;
}

} // namespace tumble
