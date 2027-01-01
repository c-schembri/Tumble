#include "world/world_impl.hpp"

namespace tumble {

bool WorldImpl::should_collide(i32 collider_a, i32 collider_b) const
{
  const ColliderRecord &a = colliders[collider_a];
  const ColliderRecord &b = colliders[collider_b];
  const bool passes_filters = (a.filter.category & b.filter.mask) && (b.filter.category & a.filter.mask);
  const bool has_convex = a.shape.is_convex() || b.shape.is_convex();
  const bool are_triggers = a.trigger && b.trigger;
  if (a.body == b.body || !passes_filters || !has_convex || are_triggers) {
    return false;
  }

  const BodyRecord &body_a = bodies[a.body];
  const BodyRecord &body_b = bodies[b.body];
  if (a.trigger || b.trigger) {
    return body_a.type != BodyType::static_body || body_b.type != BodyType::static_body;
  }
  if (!body_a.is_dynamic() && !body_b.is_dynamic()) {
    return false;
  }

  bool is_allowed = true;
  if (body_a.first_joint && body_b.first_joint) {
    for_each_joint_of(a.body, [&](i32 joint, i32 other) {
      if (other == b.body && !joints[joint].collide_connected) {
        is_allowed = false;
      }
    });
  }
  return is_allowed;
}

void WorldImpl::create_contact(i32 collider_a, i32 collider_b)
{
  // The functions that generate contacts want the simpler shape first.
  const ShapeType type_a = colliders[collider_a].shape.type();
  const ShapeType type_b = colliders[collider_b].shape.type();
  const bool is_reversed = type_a > type_b || (type_a == type_b && collider_a > collider_b);
  if (is_reversed) {
    std::swap(collider_a, collider_b);
  }

  const i32 index = allocate_record(contacts, free_contacts);
  const ColliderRecord &a = colliders[collider_a];
  const ColliderRecord &b = colliders[collider_b];
  ContactRecord &contact = contacts[index];
  contact = {};
  contact.alive = true;
  contact.collider_a = collider_a;
  contact.collider_b = collider_b;
  contact.body_a = a.body;
  contact.body_b = b.body;
  contact.sensor = a.trigger || b.trigger;
  contact.single_point = a.shape.type() == ShapeType::sphere && b.shape.is_convex();
  contact.on_surface = !b.shape.is_convex();
  if (contact.on_surface && !contact.sensor) {
    contact.manifold_slots = manifold_limit;
    contact.more_manifolds = std::make_unique<Manifold[]>(manifold_limit - 1);
  }
  contact.combine_materials(a.material, b.material);

  // Tolerances shrink with the smaller shape, so tiny objects behave like large ones.
  const f32 thickness = std::min(a.thickness, b.thickness);
  contact.slop = std::min(0.005f, 0.01f * thickness);
  contact.margin = std::min(0.02f, 0.1f * thickness);

  add_link(contacts, {index, 0}, bodies[a.body].first_contact);
  add_link(contacts, {index, 1}, bodies[b.body].first_contact);
  pairs.insert(PairMap::key_of(collider_a, collider_b), index);
  if (bodies[a.body].state || bodies[b.body].state) {
    wake_contact(index);
  }
}

void WorldImpl::destroy_contact(i32 index)
{
  ContactRecord &contact = contacts[index];
  if (contact.touching && contact.sensor) {
    (stepping ? triggers_exited : pending_triggers_exited).push_back(trigger_event(contact));
  } else if (contact.touching) {
    (stepping ? contacts_ended : pending_contacts_ended)
      .push_back({collider_handle(contact.collider_a), collider_handle(contact.collider_b)});
  }

  sleep_contact(index);
  remove_link(contacts, {index, 0}, bodies[contact.body_a].first_contact);
  remove_link(contacts, {index, 1}, bodies[contact.body_b].first_contact);
  pairs.erase(PairMap::key_of(contact.collider_a, contact.collider_b));
  contact.alive = false;
  contact.more_manifolds.reset();
  free_contacts.push_back(index);
}

void WorldImpl::wake_contact(i32 index)
{
  ContactRecord &contact = contacts[index];
  if (contact.awake_index >= 0) {
    return;
  }

  contact.awake_index = i32(awake_contacts.size());
  awake_contacts.push_back(index);
  if (contact.sensor) {
    return;
  }
  for (i32 slot = 0; slot < contact.manifold_slots; slot++) {
    if (contact.manifold(slot).count > 0) {
      add_to_graph(index, slot);
    }
  }
}

void WorldImpl::sleep_contact(i32 index)
{
  ContactRecord &contact = contacts[index];
  if (contact.awake_index < 0) {
    return;
  }

  for (i32 slot = 0; slot < contact.manifold_slots; slot++) {
    if (contact.manifold(slot).color >= 0) {
      remove_from_graph(index, slot);
    }
  }
  const i32 last = awake_contacts.back();
  awake_contacts[contact.awake_index] = last;
  contacts[last].awake_index = contact.awake_index;
  awake_contacts.pop_back();
  contact.awake_index = -1;
}

TriggerEvent WorldImpl::trigger_event(const ContactRecord &contact) const
{
  const Collider a = collider_handle(contact.collider_a);
  const Collider b = collider_handle(contact.collider_b);
  return colliders[contact.collider_a].trigger ? TriggerEvent{a, b} : TriggerEvent{b, a};
}

} // namespace tumble
