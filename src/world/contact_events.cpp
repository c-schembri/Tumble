#include "world/world_impl.hpp"

namespace tumble {
namespace {

bool is_touching(const ContactRecord &contact)
{
  f32 gap = FLT_MAX;
  f32 peak_impulse = 0;
  for (i32 slot = 0; slot < contact.manifold_slots; slot++) {
    const Manifold &manifold = contact.manifold(slot);
    for (i32 i = 0; i < manifold.count; i++) {
      gap = std::min(gap, manifold.points[i].separation);
      peak_impulse = std::max(peak_impulse, manifold.points[i].peak_impulse);
    }
  }

  // Manifolds include nearby points that don't touch yet. A push, or a gap within tolerance, counts as touching.
  const f32 tolerance = contact.touching ? contact.slop : 0.2f * contact.slop;
  return peak_impulse > 0 || gap <= tolerance;
}

const Manifold &hardest_manifold(const ContactRecord &contact)
{
  const Manifold *hardest = &contact.first_manifold;
  for (i32 slot = 1; slot < contact.manifold_slots; slot++) {
    const Manifold &manifold = contact.manifold(slot);
    const bool is_harder = hardest->count == 0 || manifold.approach_speed > hardest->approach_speed;
    if (manifold.count > 0 && is_harder) {
      hardest = &manifold;
    }
  }
  return *hardest;
}

const ManifoldPoint &hardest_point(const Manifold &manifold)
{
  return *std::max_element(
    manifold.points,
    manifold.points + manifold.count,
    [](const ManifoldPoint &a, const ManifoldPoint &b) {
      return a.peak_impulse < b.peak_impulse;
    });
}

} // namespace

void WorldImpl::report_contacts()
{
  const i32 count = i32(awake_contacts.size());
  contact_changes.resize(static_cast<std::size_t>(count));
  jobs.parallel_for(count, 256, [&](i32 begin, i32 end) {
    for (i32 i = begin; i < end; i++) {
      if (i + 8 < count) {
        prefetch(&contacts[awake_contacts[i + 8]], sizeof(ContactRecord) / 64);
      }
      const ContactRecord &contact = contacts[awake_contacts[i]];
      const bool has_changed = !contact.sensor && is_touching(contact) != contact.touching;
      contact_changes[i] = has_changed ? ContactChange::touch_changed : ContactChange::none;
    }
  });

  for (i32 i = 0; i < count; i++) {
    if (contact_changes[i] == ContactChange::none) {
      continue;
    }

    ContactRecord &contact = contacts[awake_contacts[i]];
    const Collider a = collider_handle(contact.collider_a);
    const Collider b = collider_handle(contact.collider_b);
    contact.touching = !contact.touching;
    if (!contact.touching) {
      contacts_ended.push_back({a, b});
      continue;
    }

    contacts_began.push_back({a, b});
    const Manifold &manifold = hardest_manifold(contact);
    if (manifold.count > 0 && manifold.approach_speed > options.hit_speed) {
      const Vec3 point = bodies[contact.body_a].center_of_mass + hardest_point(manifold).arm_a;
      hits.push_back({a, b, point, manifold.normal, manifold.approach_speed});
    }
  }
}

} // namespace tumble
