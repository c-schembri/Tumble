#include "geometry/extents.hpp"
#include "geometry/primitives.hpp"
#include "world/checks.hpp"
#include "world/world_impl.hpp"

namespace tumble {
namespace {

// Room to move before a body has to be looked at again.
Aabb with_margin(const Aabb &box)
{
  return box.expanded(std::min(0.1f, 0.15f * max_component(box.half_extents())));
}

} // namespace

i32 WorldImpl::add_collider(i32 body_index, const ColliderOptions &collider_options)
{
  require_idle();
  detail::require(is_finite_pose(collider_options.local), "the local pose of a collider must be finite");
  detail::require(is_usable(collider_options.material), "material values must be finite and not negative");

  const i32 index = allocate_record(colliders, free_colliders);
  ColliderRecord &collider = colliders[index];
  const u32 generation = collider.generation;
  collider = {};
  collider.generation = generation;
  collider.alive = true;
  collider.body = body_index;
  collider.shape = collider_options.shape;
  collider.local_pose = {collider_options.local.position, normalize(collider_options.local.rotation)};
  collider.material = collider_options.material;
  collider.filter = collider_options.filter;
  collider.trigger = collider_options.trigger;
  collider.queryable = collider_options.queryable;
  collider.user_data = collider_options.user_data;
  collider.thickness = thickness_of(collider.shape);

  // Append, so that the colliders of a body keep the order in which they were added.
  BodyRecord &body = bodies[body_index];
  i32 last = -1;
  for_each_collider_of(body_index, [&](i32 existing) {
    last = existing;
  });
  collider.previous = last;
  i32 &link = last >= 0 ? colliders[last].next : body.first_collider;
  link = index;

  update_mass(body_index);
  if (body.enabled) {
    add_to_tree(index);
  }
  wake(body_index);
  return index;
}

void WorldImpl::remove_collider(i32 collider)
{
  const i32 body = colliders[collider].body;
  destroy_collider(collider);
  update_mass(body);
  wake(body);
}

void WorldImpl::destroy_collider(i32 index)
{
  require_idle();
  destroy_contacts_of(index);
  remove_from_tree(index);

  ColliderRecord &collider = colliders[index];
  if (collider.next >= 0) {
    colliders[collider.next].previous = collider.previous;
  }
  i32 &link = collider.previous >= 0 ? colliders[collider.previous].next : bodies[collider.body].first_collider;
  link = collider.next;

  collider.alive = false;
  collider.generation++;
  // Release shared geometry.
  collider.shape = Shape::sphere(1);
  free_colliders.push_back(index);
}

void WorldImpl::add_to_tree(i32 index)
{
  ColliderRecord &collider = colliders[index];
  const BodyRecord &body = bodies[collider.body];
  place_collider(collider, body);
  collider.in_static_tree = body.type == BodyType::static_body;
  collider.fat_bounds = collider.in_static_tree ? collider.bounds : with_margin(collider.bounds);
  Tree &tree = collider.in_static_tree ? static_tree : moving_tree;
  collider.leaf = tree.insert(collider.fat_bounds, index);
  mark_moved(index);
}

void WorldImpl::remove_from_tree(i32 index)
{
  ColliderRecord &collider = colliders[index];
  if (collider.leaf < 0) {
    return;
  }
  Tree &tree = collider.in_static_tree ? static_tree : moving_tree;
  tree.remove(collider.leaf);
  collider.leaf = -1;
}

void WorldImpl::replace_in_tree(i32 index)
{
  ColliderRecord &collider = colliders[index];
  if (collider.in_static_tree) {
    renew_in_tree(index);
    return;
  }

  if (place_collider(collider, bodies[collider.body])) {
    // Grow the tree around the new place. The next step rebuilds the affected part.
    collider.fat_bounds = with_margin(collider.bounds);
    moving_tree.enlarge(collider.leaf, collider.fat_bounds);
    mark_moved(index);
  }
}

void WorldImpl::renew_in_tree(i32 index)
{
  const bool is_in_tree = colliders[index].leaf >= 0;
  if (is_in_tree) {
    remove_from_tree(index);
    add_to_tree(index);
  }
}

void WorldImpl::mark_moved(i32 collider)
{
  if (!colliders[collider].moved) {
    colliders[collider].moved = true;
    moved_colliders.push_back(collider);
  }
}

void WorldImpl::destroy_contacts_of(i32 collider)
{
  for_each_contact_of(colliders[collider].body, [&](i32 index, i32) {
    const ContactRecord &contact = contacts[index];
    const bool is_involved = contact.collider_a == collider || contact.collider_b == collider;
    if (!is_involved) {
      return;
    }
    if (!contact.sensor && contact.has_points()) {
      wake_both(contact);
    }
    destroy_contact(index);
  });
}

void WorldImpl::refresh_contacts_of(i32 collider)
{
  require_idle();
  destroy_contacts_of(collider);
  if (colliders[collider].leaf >= 0) {
    mark_moved(collider);
  }
  wake(colliders[collider].body);
}

} // namespace tumble
