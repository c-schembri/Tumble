#pragma once

#include <tumble/character.hpp>
#include <tumble/events.hpp>
#include <tumble/joint.hpp>
#include <tumble/query.hpp>
#include <initializer_list>

namespace tumble {

struct WorldOptions {
  Vec3 gravity{0, -9.81f, 0};
  /// Solver passes per step. More make stacks and joints stiffer.
  i32 substeps = 4;
  /// Threads used by step(), including the caller. 0 uses every hardware thread. The results don't depend on it.
  i32 threads = 1;
  bool sleeping = true;
  /// Stop fast bodies from tunnelling through static geometry.
  bool continuous = true;
  /// Slower impacts don't bounce, in m/s.
  f32 restitution_threshold = 0.5f;
  /// Contacts that begin faster than this are reported as hits, in m/s.
  f32 hit_speed = 1.0f;
  /// Bodies whose every point moves slower than this may sleep, in m/s.
  f32 sleep_speed = 0.05f;
  /// How long a body must be slow before it sleeps, in seconds.
  f32 sleep_delay = 0.5f;
  /// Stiffness of the contact correction in Hz. Capped at 0.2 / substep length.
  f32 contact_frequency = 120;
  /// Damping ratio of the contact correction.
  f32 contact_damping = 0.7f;
  /// Bodies never move faster than this, in m/s. Keeps impossible setups finite.
  f32 max_linear_speed = 500;
  /// The fastest speed at which overlapping bodies are pushed apart, in m/s.
  f32 max_push_speed = 3;
  f32 joint_frequency = 60;
  f32 joint_damping = 1;
};

/// Time spent in the last step, in milliseconds, and object counts.
struct StepStats {
  f32 total = 0;
  f32 broad_phase = 0;
  f32 narrow_phase = 0;
  f32 contact_update = 0;
  f32 solve = 0;
  f32 finish = 0;
  f32 continuous = 0;
  f32 sleep = 0;
  i32 bodies = 0;
  i32 awake_bodies = 0;
  i32 colliders = 0;
  i32 joints = 0;
  i32 contacts = 0;
  i32 touching_contacts = 0;
  i32 colors = 0;
  i32 threads = 1;
};

/// Simulates rigid bodies.
///
/// Use a world from one thread at a time. Its queries are an exception: they are const and may run from several threads
/// at once, though not during step(). Moving a world keeps its handles valid; destroying it does not.
class World {
public:
  explicit World(const WorldOptions &options = {});
  ~World();

  World(World &&) noexcept;
  World &operator=(World &&) noexcept;

  Body create_body(const BodyOptions &options);
  Body create_body(const BodyOptions &options, const ColliderOptions &collider);
  Body create_body(const BodyOptions &options, std::initializer_list<ColliderOptions> colliders);
  Body create_static(const ColliderOptions &collider, const Transform &pose = {});

  Joint create_joint(const FixedJointOptions &options);
  Joint create_joint(const BallJointOptions &options);
  Joint create_joint(const HingeJointOptions &options);
  Joint create_joint(const SliderJointOptions &options);
  Joint create_joint(const DistanceJointOptions &options);

  /// Advances the simulation. Use the same `seconds` every time for reproducible results.
  void step(f32 seconds);

  const Events &events() const;
  const StepStats &stats() const;

  Vec3 gravity() const;
  void set_gravity(Vec3 gravity);
  void set_substeps(i32 count);
  void set_sleeping(bool enabled);
  void set_continuous(bool enabled);

  /// Sets an extra test for two colliders that come close; false keeps them from interacting. It is called from several
  /// threads at once unless WorldOptions::threads is 1.
  void set_pair_filter(detail::Function<bool(const Collider &, const Collider &)> filter);

  Array<Body> bodies() const;
  Array<Joint> joints() const;

  /// The first hit along the ray.
  std::optional<RayHit> raycast(const Ray &ray, const QueryFilter &filter = {}) const;
  /// Whether anything is in the way, for example of a line of sight. Faster than looking for the first hit.
  bool raycast_any(const Ray &ray, const QueryFilter &filter = {}) const;
  /// Every hit along the ray, nearest first.
  Array<RayHit> raycast_all(const Ray &ray, const QueryFilter &filter = {}) const;
  /// Sweeps a convex shape along `motion` and returns the first hit. Objects that already overlap are hit at fraction
  /// 0.
  std::optional<CastHit> shape_cast(
    const Shape &shape,
    const Transform &start,
    Vec3 motion,
    const QueryFilter &filter = {}) const;

  /// Colliders that overlap a shape or contain a point, sorted by Collider::index().
  Array<Collider> overlap(const Shape &shape, const Transform &pose, const QueryFilter &filter = {}) const;
  Array<Collider> overlap(Vec3 point, const QueryFilter &filter = {}) const;
  /// Colliders whose bounds overlap a box.
  Array<Collider> overlap(const Aabb &box, const QueryFilter &filter = {}) const;

  /// Whether anything overlaps a shape, for example to find a free place.
  bool overlaps(const Shape &shape, const Transform &pose, const QueryFilter &filter = {}) const;
  /// Visits the colliders that overlap a shape until `visit` returns false, in no particular order and without
  /// allocating.
  void for_each_overlap(
    const Shape &shape,
    const Transform &pose,
    detail::FunctionRef<bool(const Collider &)> visit,
    const QueryFilter &filter = {}) const;

  /// Exact tests between two bodies, regardless of filters.
  bool overlaps(const Body &a, const Body &b) const;
  Array<ContactManifold> collide(const Body &a, const Body &b, f32 margin = 0) const;

  /// Walks or falls for `seconds`: slides along walls, climbs stairs and stays on the ground. The same arguments in the
  /// same world always give the same result, so clients can predict and replay moves. Characters are not part of the
  /// world and don't block each other; give a kinematic body to those that should be seen by it.
  CharacterState move_character(const CharacterOptions &options, const CharacterState &state, f32 seconds) const;
  /// Moves many characters in place, using the threads of the world.
  void move_characters(const CharacterOptions &options, std::span<CharacterState> states, f32 seconds);

  /// Visits the touching contacts of the last step, of the whole world or of one body.
  void for_each_contact(detail::FunctionRef<void(const ContactInfo &)> visit) const;
  void for_each_contact(const Body &body, detail::FunctionRef<void(const ContactInfo &)> visit) const;
  /// Collides a convex shape with the world and visits everything up to `margin` away, in no particular order. The
  /// shape need not belong to a body, so this is a building block for movement of your own.
  void for_each_contact(
    const Shape &shape,
    const Transform &pose,
    detail::FunctionRef<void(const ShapeContact &)> visit,
    f32 margin = 0,
    const QueryFilter &filter = {}) const;

  Array<DebugLine> debug_lines(const DebugOptions &options = {}) const;

private:
  // Not nested, because handles refer to it too.
  std::unique_ptr<WorldImpl> impl_;
};

} // namespace tumble
