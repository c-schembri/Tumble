#include "world/world_impl.hpp"

namespace tumble {

i32 WorldImpl::create_joint(JointRecord record, const Body &a, const Body &b, Vec3 anchor_a, Vec3 anchor_b, Vec3 axis)
{
  require_idle();
  const i32 body_a = index_of(a);
  const i32 body_b = b == Body{} ? -1 : index_of(b);
  const Vec3 unit_axis = normalize(axis);
  const auto is_ordered = [](const std::optional<Range> &range) {
    return !range || range->min <= range->max;
  };
  detail::require(body_a != body_b, "a joint needs two different bodies");
  detail::require(is_finite(anchor_a) && is_finite(anchor_b), "the anchors of a joint must be finite");
  detail::require(!(unit_axis == Vec3{}), "the axis of a joint must not be zero");
  detail::require(is_ordered(record.limits), "the lower limit of a joint must not exceed the upper one");
  detail::require(is_ordered(record.twist_limit), "the lower twist limit must not exceed the upper one");

  const Transform pose_a = bodies[body_a].transform();
  const Transform pose_b = body_b >= 0 ? bodies[body_b].transform() : Transform{};
  const Quat frame = Quat::between({1, 0, 0}, unit_axis);
  record.alive = true;
  record.body_a = body_a;
  record.body_b = body_b;
  record.local_anchor_a = inverse_transform(pose_a, anchor_a);
  record.local_anchor_b = inverse_transform(pose_b, anchor_b);
  record.local_frame_a = conjugate(pose_a.rotation) * frame;
  record.local_frame_b = conjugate(pose_b.rotation) * frame;

  const i32 joint = allocate_record(joints, free_joints);
  record.generation = joints[joint].generation;
  joints[joint] = record;
  add_link(joints, {joint, 0}, bodies[body_a].first_joint);
  if (body_b >= 0) {
    add_link(joints, {joint, 1}, bodies[body_b].first_joint);
  }

  if (!record.collide_connected && body_b >= 0) {
    for_each_contact_of(body_a, [&](i32 contact, i32 other) {
      if (!contacts[contact].sensor && other == body_b) {
        destroy_contact(contact);
      }
    });
  }

  // Wake both ends as one island, and add the joint in case they were awake already.
  wake_both(record);
  const bool is_enabled = bodies[body_a].enabled && (body_b < 0 || bodies[body_b].enabled);
  const bool is_awake = bodies[body_a].state || (body_b >= 0 && bodies[body_b].state);
  if (is_enabled && is_awake) {
    add_joint_to_graph(joint);
  }
  return joint;
}

void WorldImpl::destroy_joint(i32 index)
{
  require_idle();
  JointRecord &joint = joints[index];
  wake_both(joint);
  remove_joint_from_graph(index);
  remove_link(joints, {index, 0}, bodies[joint.body_a].first_joint);
  if (joint.body_b >= 0) {
    remove_link(joints, {index, 1}, bodies[joint.body_b].first_joint);
  }

  if (!joint.collide_connected && joint.body_b >= 0) {
    // The two bodies may collide again.
    for_each_collider_of(joint.body_a, [&](i32 collider) {
      if (colliders[collider].leaf >= 0) {
        mark_moved(collider);
      }
    });
  }
  joint.alive = false;
  joint.generation++;
  free_joints.push_back(index);
}

WorldImpl::JointFrames WorldImpl::frames_of(const JointRecord &joint) const
{
  const Transform pose_a = bodies[joint.body_a].transform();
  const Transform pose_b = joint.body_b >= 0 ? bodies[joint.body_b].transform() : Transform{};
  return {
    pose_a * Transform{joint.local_anchor_a, joint.local_frame_a},
    pose_b * Transform{joint.local_anchor_b, joint.local_frame_b}};
}

f32 WorldImpl::joint_value(const JointRecord &joint) const
{
  const JointFrames frames = frames_of(joint);
  const Vec3 axis_a = rotate(frames.a.rotation, {1, 0, 0});
  const Vec3 offset = frames.b.position - frames.a.position;
  switch (joint.type) {
  case JointType::fixed:
    return 0;
  case JointType::ball: {
    const Vec3 axis_b = rotate(frames.b.rotation, {1, 0, 0});
    return detail::arc_tangent(length(cross(axis_a, axis_b)), dot(axis_a, axis_b));
  }
  case JointType::hinge: {
    const Quat relative = conjugate(frames.a.rotation) * frames.b.rotation;
    const f32 angle = 2 * detail::arc_tangent(relative.x, relative.w);
    return angle + 2 * pi * std::round((joint.angle - angle) / (2 * pi));
  }
  case JointType::slider:
    return dot(offset, axis_a);
  case JointType::distance:
    return length(offset);
  }
  return 0;
}

f32 WorldImpl::joint_speed(const JointRecord &joint) const
{
  static const BodyRecord world_body;
  const BodyRecord &a = bodies[joint.body_a];
  const BodyRecord &b = joint.body_b >= 0 ? bodies[joint.body_b] : world_body;
  const JointFrames frames = frames_of(joint);
  const Vec3 axis_a = rotate(frames.a.rotation, {1, 0, 0});
  const Vec3 angular_velocity = b.angular_velocity - a.angular_velocity;
  const Vec3 velocity_b = b.velocity_at(frames.b.position);
  switch (joint.type) {
  case JointType::fixed:
    return 0;
  case JointType::ball: {
    const Vec3 axis_b = rotate(frames.b.rotation, {1, 0, 0});
    return dot(angular_velocity, normalize(cross(axis_a, axis_b)));
  }
  case JointType::hinge:
    return dot(angular_velocity, axis_a);
  case JointType::slider:
    return dot(velocity_b - a.velocity_at(frames.b.position), axis_a);
  case JointType::distance:
    return dot(velocity_b - a.velocity_at(frames.a.position), normalize(frames.b.position - frames.a.position));
  }
  return 0;
}

} // namespace tumble
