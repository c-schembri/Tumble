#include "world/world_impl.hpp"
#include <cstring>

namespace tumble {
namespace {

// Whether two unit normals are close enough for friction and impulses to carry over.
constexpr f32 cos_similar_normals = 0.9f;

// How a body moved since the manifolds of a contact were generated.
struct Displacement {
  Vec3 movement;
  Vec3 rotation;

  Displacement(const BodyRecord &body, Vec3 old_center, Quat old_rotation)
      : movement(body.center_of_mass - old_center), rotation((body.rotation * conjugate(old_rotation)).xyz() * 2)
  {
    // The quaternions of one rotation have either sign.
    const Quat &now = body.rotation;
    const bool is_flipped = dot(now.xyz(), old_rotation.xyz()) + now.w * old_rotation.w < 0;
    sign = is_flipped ? -1.0f : 1.0f;
  }

  bool is_within(f32 squared_limit, f32 reach) const
  {
    return dot(movement, movement) < squared_limit && dot(rotation, rotation) * reach * reach < squared_limit;
  }

  f32 sign;
};

// When neither body moved noticeably since the manifolds were generated, updates their separations to first order and
// returns true.
bool reuse_manifolds(ContactRecord &contact, const BodyRecord &body_a, const BodyRecord &body_b)
{
  if (!contact.has_poses) {
    return false;
  }

  const Displacement a(body_a, contact.center_a, contact.rotation_a);
  const Displacement b(body_b, contact.center_b, contact.rotation_b);
  const f32 limit = 0.1f * contact.slop;
  if (!a.is_within(limit * limit, body_a.reach) || !b.is_within(limit * limit, body_b.reach)) {
    return false;
  }

  for (i32 slot = 0; slot < contact.manifold_slots; slot++) {
    Manifold &manifold = contact.manifold(slot);
    for (i32 i = 0; i < manifold.count; i++) {
      ManifoldPoint &point = manifold.points[i];
      const Vec3 drift = b.movement - a.movement + cross(b.rotation, point.arm_b) * b.sign -
        cross(a.rotation, point.arm_a) * a.sign;
      point.separation = point.initial_separation + dot(drift, manifold.normal);
    }
  }
  return true;
}

// Decides which new manifold goes into which slot, so that it meets the old one it continues. Unused slots get -1.
void assign_slots(
  const Manifold (&old)[manifold_limit],
  const LocalManifold (&fresh)[manifold_limit],
  i32 fresh_count,
  const Mat3 &rotation,
  i32 (&sources)[manifold_limit])
{
  bool is_taken[manifold_limit] = {};
  for (i32 slot = 0; slot < manifold_limit; slot++) {
    if (old[slot].count == 0) {
      continue;
    }

    f32 best_alignment = cos_similar_normals;
    i32 best = -1;
    for (i32 i = 0; i < fresh_count; i++) {
      const f32 alignment = is_taken[i] ? -1 : dot(rotation * fresh[i].normal, old[slot].normal);
      if (alignment > best_alignment) {
        best_alignment = alignment;
        best = i;
      }
    }
    if (best >= 0) {
      sources[slot] = best;
      is_taken[best] = true;
    }
  }

  for (i32 i = 0; i < fresh_count; i++) {
    if (is_taken[i]) {
      continue;
    }

    // Prefer slots that are still in the constraint graph.
    i32 chosen = -1;
    for (i32 slot = 0; slot < manifold_limit; slot++) {
      const bool is_better = chosen < 0 || (old[slot].count > 0 && old[chosen].count == 0);
      if (sources[slot] < 0 && is_better) {
        chosen = slot;
      }
    }
    sources[chosen] = i;
  }
}

// Gives the points of a manifold the impulses of the old points that they continue.
void carry_over_impulses(Manifold &manifold, const Manifold &old, f32 squared_weld_distance)
{
  u32 taken = 0;
  const auto take_first = [&](ManifoldPoint &point, auto &&matches) {
    for (i32 i = 0; i < old.count; i++) {
      const bool is_taken = (taken >> i & 1) != 0;
      if (!is_taken && matches(old.points[i])) {
        point.impulse = old.points[i].impulse;
        taken |= 1u << i;
        return;
      }
    }
  };

  for (i32 i = 0; i < manifold.count; i++) {
    ManifoldPoint &point = manifold.points[i];
    take_first(point, [&](const ManifoldPoint &candidate) {
      return candidate.id == point.id;
    });
  }

  // Points whose features changed still match an old point close by.
  for (i32 i = 0; i < manifold.count; i++) {
    ManifoldPoint &point = manifold.points[i];
    if (point.impulse > 0) {
      continue;
    }
    take_first(point, [&](const ManifoldPoint &candidate) {
      return length_squared(candidate.arm_a - point.arm_a) < squared_weld_distance;
    });
  }
}

ContactChange update_sensor(ContactRecord &contact, const ColliderRecord &a, const ColliderRecord &b)
{
  const bool is_touching = a.bounds.overlaps(b.bounds) && overlaps(a.shape, a.world_pose, b.shape, b.world_pose);
  if (is_touching == contact.touching) {
    return ContactChange::none;
  }
  contact.touching = is_touching;
  return ContactChange::touch_changed;
}

// Writes only to `contact`, because this runs in parallel.
ContactChange update_contact(const WorldImpl &world, ContactRecord &contact)
{
  const ColliderRecord &a = world.colliders[contact.collider_a];
  const ColliderRecord &b = world.colliders[contact.collider_b];
  if (!a.fat_bounds.overlaps(b.fat_bounds)) {
    return ContactChange::separated;
  }
  if (contact.sensor) {
    return update_sensor(contact, a, b);
  }

  // Most pairs are only near each other.
  const bool may_touch = a.bounds.expanded(contact.margin).overlaps(b.bounds);
  if (!may_touch && !contact.has_points()) {
    contact.has_poses = false;
    return ContactChange::none;
  }

  const BodyRecord &body_a = world.bodies[contact.body_a];
  const BodyRecord &body_b = world.bodies[contact.body_b];
  if (reuse_manifolds(contact, body_a, body_b)) {
    return ContactChange::none;
  }
  contact.center_a = body_a.center_of_mass;
  contact.center_b = body_b.center_of_mass;
  contact.rotation_a = body_a.rotation;
  contact.rotation_b = body_b.rotation;
  contact.has_poses = true;

  LocalManifold fresh[manifold_limit];
  i32 fresh_count = 0;
  const Transform &space = contact.on_surface ? b.world_pose : a.world_pose;
  if (may_touch && contact.on_surface) {
    const Transform a_to_b = relative_to(b.world_pose, a.world_pose);
    fresh_count = collide_surface(a.shape, b.shape, a_to_b, contact.margin, fresh);
  } else if (may_touch) {
    const Transform b_to_a = relative_to(a.world_pose, b.world_pose);
    fresh[0] = collide_convex(a.shape, b.shape, b_to_a, contact.margin, contact.last_axis);
    fresh_count = fresh[0].count > 0 ? 1 : 0;
  }

  const Mat3 rotation = to_mat3(space.rotation);
  Manifold old[manifold_limit];
  i32 sources[manifold_limit] = {-1, -1, -1, -1};
  if (contact.manifold_slots == 1) {
    sources[0] = fresh_count - 1;
    if (contact.first_manifold.count > 0) {
      old[0] = contact.first_manifold;
    }
  } else {
    for (i32 slot = 0; slot < manifold_limit; slot++) {
      old[slot] = contact.manifold(slot);
    }
    assign_slots(old, fresh, fresh_count, rotation, sources);
  }

  // Convert the new manifolds to world space and let them take over from the old ones.
  const Vec3 offset_a = space.position - body_a.center_of_mass;
  const Vec3 offset_b = space.position - body_b.center_of_mass;
  const f32 weld_distance = 0.05f * std::min(a.thickness, b.thickness);
  ContactChange change = ContactChange::none;
  for (i32 slot = 0; slot < contact.manifold_slots; slot++) {
    Manifold &manifold = contact.manifold(slot);
    const bool had_points = manifold.count > 0;
    const bool has_points = sources[slot] >= 0;
    if (had_points != has_points) {
      change = ContactChange::manifolds_changed;
    }
    if (!has_points) {
      manifold.count = 0;
      continue;
    }

    const LocalManifold &local = fresh[sources[slot]];
    manifold.count = local.count;
    manifold.normal = rotation * local.normal;
    for (i32 i = 0; i < local.count; i++) {
      const Vec3 position = rotation * local.points[i].position;
      ManifoldPoint &point = manifold.points[i];
      point.arm_a = position + offset_a;
      point.arm_b = position + offset_b;
      point.separation = local.points[i].separation;
      point.initial_separation = local.points[i].separation;
      point.impulse = 0;
      point.peak_impulse = 0;
      point.id = local.points[i].id;
    }

    const bool continues_old = had_points && dot(manifold.normal, old[slot].normal) > cos_similar_normals;
    if (continues_old) {
      carry_over_impulses(manifold, old[slot], weld_distance * weld_distance);
    } else {
      manifold.friction = {};
      manifold.twist = 0;
    }
  }
  return change;
}

// Loads what the coming contacts need, in the order in which one leads to the other.
void prefetch_contacts(const WorldImpl &world, i32 current)
{
  const i32 count = i32(world.awake_contacts.size());
  const auto contact_at = [&](i32 index) -> const ContactRecord & {
    return world.contacts[world.awake_contacts[index]];
  };
  if (current + 16 < count) {
    prefetch(&contact_at(current + 16), 2);
  }
  if (current + 8 < count) {
    const ContactRecord &contact = contact_at(current + 8);
    prefetch(&world.colliders[contact.collider_a], 3);
    prefetch(&world.colliders[contact.collider_b], 3);
  }
  if (current + 4 < count) {
    // Another thread may be writing this contact, but colors change only in update_graph().
    const ContactRecord &contact = contact_at(current + 4);
    if (contact.first_manifold.color >= 0) {
      prefetch(&contact.first_manifold, 4);
      prefetch(&world.bodies[contact.body_a], 2);
      prefetch(&world.bodies[contact.body_b], 2);
    }
  }
}

} // namespace

void WorldImpl::update_contacts()
{
  const i32 count = i32(awake_contacts.size());
  contact_changes.resize(static_cast<std::size_t>(pad8(count)));
  // update_graph() reads eight entries at a time.
  std::fill(contact_changes.begin() + count, contact_changes.end(), ContactChange::none);
  jobs.parallel_for(count, 64, [&](i32 begin, i32 end) {
    for (i32 i = begin; i < end; i++) {
      prefetch_contacts(*this, i);
      contact_changes[i] = update_contact(*this, contacts[awake_contacts[i]]);
    }
  });
}

void WorldImpl::update_graph()
{
  // Collect first, because waking and destroying contacts reorders the awake ones.
  Array<std::pair<i32, ContactChange>> changed;
  const i32 count = i32(awake_contacts.size());
  for (i32 i = 0; i < count; i += 8) {
    u64 eight_changes;
    std::memcpy(&eight_changes, &contact_changes[i], 8);
    if (eight_changes == 0) {
      continue;
    }
    for (i32 k = i; k < std::min(i + 8, count); k++) {
      if (contact_changes[k] != ContactChange::none) {
        changed.push_back({awake_contacts[k], contact_changes[k]});
      }
    }
  }

  for (const auto &[index, change] : changed) {
    ContactRecord &contact = contacts[index];
    if (change == ContactChange::separated) {
      destroy_contact(index);
      continue;
    }
    if (change == ContactChange::touch_changed) {
      (contact.touching ? triggers_entered : triggers_exited).push_back(trigger_event(contact));
      continue;
    }

    for (i32 slot = 0; slot < contact.manifold_slots; slot++) {
      const bool has_points = contact.manifold(slot).count > 0;
      const bool is_in_graph = contact.manifold(slot).color >= 0;
      if (has_points && !is_in_graph) {
        add_to_graph(index, slot);
      } else if (!has_points && is_in_graph) {
        remove_from_graph(index, slot);
      }
    }
    if (contact.has_points()) {
      for (const i32 body : {contact.body_a, contact.body_b}) {
        if (bodies[body].is_dynamic() && !bodies[body].state) {
          wake(body);
        }
      }
    }
  }
}

} // namespace tumble
