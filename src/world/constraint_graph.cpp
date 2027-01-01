#include "world/world_impl.hpp"
#include <bit>

namespace tumble {

i32 WorldImpl::allocate_color(i32 body_a, i32 body_b)
{
  const auto is_dynamic = [&](i32 body) {
    return body >= 0 && bodies[body].is_dynamic();
  };
  const bool a_is_dynamic = is_dynamic(body_a);
  const bool b_is_dynamic = is_dynamic(body_b);
  const u64 used = (a_is_dynamic ? bodies[body_a].colors : 0) | (b_is_dynamic ? bodies[body_b].colors : 0);
  if (used == ~u64(0)) {
    return overflow_color;
  }

  // Constraints against immovable bodies take the last colors: solved last, they hold best.
  const bool takes_first = a_is_dynamic && b_is_dynamic;
  const i32 color = takes_first ? std::countr_one(used) : color_count - 1 - std::countl_one(used);
  const u64 bit = u64(1) << color;
  if (a_is_dynamic) {
    bodies[body_a].colors |= bit;
  }
  if (b_is_dynamic) {
    bodies[body_b].colors |= bit;
  }
  return color;
}

void WorldImpl::release_color(i32 body, i32 color)
{
  if (color != overflow_color && body >= 0 && bodies[body].is_dynamic()) {
    bodies[body].colors &= ~(u64(1) << color);
  }
}

void WorldImpl::add_to_graph(i32 contact_index, i32 slot)
{
  ContactRecord &contact = contacts[contact_index];
  Manifold &manifold = contact.manifold(slot);
  manifold.color = allocate_color(contact.body_a, contact.body_b);
  Array<ManifoldRef> &members = colors[manifold.color].contacts[contact.single_point ? 0 : 1];
  manifold.color_index = i32(members.size());
  members.push_back({contact_index, slot});
}

void WorldImpl::remove_from_graph(i32 contact_index, i32 slot)
{
  ContactRecord &contact = contacts[contact_index];
  Manifold &manifold = contact.manifold(slot);
  Array<ManifoldRef> &members = colors[manifold.color].contacts[contact.single_point ? 0 : 1];
  const ManifoldRef last = members.back();
  members[manifold.color_index] = last;
  contacts[last.contact].manifold(last.slot).color_index = manifold.color_index;
  members.pop_back();

  release_color(contact.body_a, manifold.color);
  release_color(contact.body_b, manifold.color);
  manifold.color = -1;
  manifold.color_index = -1;
}

void WorldImpl::add_joint_to_graph(i32 index)
{
  JointRecord &joint = joints[index];
  if (joint.color >= 0) {
    return;
  }

  joint.color = allocate_color(joint.body_a, joint.body_b);
  Array<i32> &members = colors[joint.color].joints;
  joint.color_index = i32(members.size());
  members.push_back(index);
  joint.awake_index = i32(awake_joints.size());
  awake_joints.push_back(index);
}

void WorldImpl::remove_joint_from_graph(i32 index)
{
  JointRecord &joint = joints[index];
  if (joint.color < 0) {
    return;
  }

  Array<i32> &members = colors[joint.color].joints;
  const i32 last_member = members.back();
  members[joint.color_index] = last_member;
  joints[last_member].color_index = joint.color_index;
  members.pop_back();

  const i32 last_awake = awake_joints.back();
  awake_joints[joint.awake_index] = last_awake;
  joints[last_awake].awake_index = joint.awake_index;
  awake_joints.pop_back();

  release_color(joint.body_a, joint.color);
  release_color(joint.body_b, joint.color);
  joint.color = -1;
  joint.color_index = -1;
  joint.awake_index = -1;
}

} // namespace tumble
