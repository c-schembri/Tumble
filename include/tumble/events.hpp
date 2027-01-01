#pragma once

#include <tumble/body.hpp>

namespace tumble {

/// Two colliders that began or stopped touching. Destroying a body ends its contacts, so a handle in `contacts_ended`
/// may be invalid.
struct ContactEvent {
  Collider a{};
  Collider b{};
};

/// A contact that began faster than WorldOptions::hit_speed.
struct HitEvent {
  Collider a{};
  Collider b{};
  Vec3 point{};
  Vec3 normal{};
  f32 approach_speed = 0;
};

struct TriggerEvent {
  Collider trigger{};
  Collider other{};
};

/// Everything that happened during the last step. Valid until the next one.
struct Events {
  /// The bodies that were awake, which are all that may have moved. This is what to draw again or send to clients.
  std::span<const Body> bodies_moved;
  /// Those of them that came to rest. They don't appear in `bodies_moved` again until something wakes them.
  std::span<const Body> bodies_fell_asleep;
  std::span<const ContactEvent> contacts_began;
  std::span<const ContactEvent> contacts_ended;
  std::span<const HitEvent> hits;
  std::span<const TriggerEvent> triggers_entered;
  std::span<const TriggerEvent> triggers_exited;
};

/// A collider that touches the shape of a query, passed to World::for_each_contact(). `manifolds` is valid only inside
/// the callback.
struct ShapeContact {
  Collider collider{};
  /// Their normals point from the shape to the collider.
  std::span<const ContactManifold> manifolds;
};

/// Two touching colliders, passed to World::for_each_contact(). `manifolds` is valid only inside the callback.
struct ContactInfo {
  Collider a{};
  Collider b{};
  std::span<const ContactManifold> manifolds;
};

} // namespace tumble
