#pragma once

#include <tumble/shape.hpp>
#include <tumble/user_data.hpp>
#include <utility>

namespace tumble {

class Body;
class Joint;
class World;
struct WorldImpl;

enum class BodyType : u8 {
  /// Never moves.
  static_body,
  /// Moves at the velocity you set and pushes dynamic bodies.
  kinematic_body,
  /// Fully simulated.
  dynamic_body
};

struct Material {
  /// Two frictions combine as sqrt(a * b).
  f32 friction = 0.5f;
  /// Two restitutions combine as max(a, b).
  f32 restitution = 0.0f;
  /// In kg / m^3. The mass of a body follows from it.
  f32 density = 1000.0f;
};

/// Two colliders interact when the category of each is in the mask of the other.
struct CollisionFilter {
  u32 category = 1;
  u32 mask = 0xFFFFFFFFu;
};

struct ColliderOptions {
  Shape shape;
  /// Pose relative to the body.
  Transform local{};
  Material material{};
  CollisionFilter filter{};
  /// Report overlaps instead of colliding. Triggers have no mass.
  bool trigger = false;
  /// Whether ray casts and other queries see it.
  bool queryable = true;
  UserData user_data{};

  ColliderOptions(Shape shape_value) : shape(std::move(shape_value))
  {
  }

  ColliderOptions(Shape shape_value, Transform pose, Material surface = {}, CollisionFilter collision_filter = {})
      : shape(std::move(shape_value)), local(pose), material(surface), filter(collision_filter)
  {
  }

  ColliderOptions(Shape shape_value, Material surface, CollisionFilter collision_filter = {})
      : shape(std::move(shape_value)), material(surface), filter(collision_filter)
  {
  }

  ColliderOptions &as_trigger()
  {
    trigger = true;
    return *this;
  }
};

/// World axes along or around which a body cannot move.
struct AxisLock {
  bool linear_x = false;
  bool linear_y = false;
  bool linear_z = false;
  bool angular_x = false;
  bool angular_y = false;
  bool angular_z = false;
};

struct BodyOptions {
  BodyType type = BodyType::dynamic_body;
  Vec3 position{};
  Quat rotation{};
  Vec3 linear_velocity{};
  Vec3 angular_velocity{};
  f32 linear_damping = 0;
  f32 angular_damping = 0;
  f32 gravity_scale = 1;
  AxisLock locks{};
  bool can_sleep = true;
  /// Never tunnel through moving bodies either, not only through static ones.
  bool bullet = false;
  UserData user_data{};
};

/// A handle to a shape attached to a body.
///
/// Handles are small values that know when their object is gone. Apart from is_valid(), using a handle whose object was
/// destroyed breaks a contract. Nothing may be changed through a handle while World::step() runs.
class Collider {
public:
  Collider() = default;

  bool is_valid() const;

  explicit operator bool() const
  {
    return is_valid();
  }

  bool operator==(const Collider &) const = default;

  u32 index() const
  {
    return index_;
  }

  Body body() const;

  const Shape &shape() const;
  void set_shape(const Shape &shape);

  Transform local_transform() const;
  void set_local_transform(const Transform &pose);
  Transform world_transform() const;
  Aabb bounds() const;

  const Material &material() const;
  void set_material(const Material &material);

  CollisionFilter filter() const;
  void set_filter(CollisionFilter filter);

  bool is_trigger() const;
  void set_trigger(bool enabled);

  bool is_queryable() const;
  void set_queryable(bool enabled);

  UserData user_data() const;
  void set_user_data(UserData data);

  bool contains(Vec3 world_point) const;
  std::optional<ShapeHit> raycast(const Ray &ray) const;

  void destroy();

private:
  friend struct WorldImpl;

  Collider(WorldImpl *world, u32 index, u32 generation) : world_(world), index_(index), generation_(generation)
  {
  }

  WorldImpl *world_ = nullptr;
  u32 index_ = 0;
  u32 generation_ = 0;
};

/// Where a body is and how it moves: what a server sends to its clients.
struct Motion {
  Transform transform{};
  /// Of the centre of mass.
  Vec3 linear_velocity{};
  Vec3 angular_velocity{};
};

/// A handle to a rigid body. The rules of Collider apply.
class Body {
public:
  Body() = default;

  bool is_valid() const;

  explicit operator bool() const
  {
    return is_valid();
  }

  bool operator==(const Body &) const = default;

  u32 index() const
  {
    return index_;
  }

  BodyType type() const;
  void set_type(BodyType type);

  Vec3 position() const;
  Quat rotation() const;
  Transform transform() const;

  /// Teleports the body and keeps its velocities.
  void set_transform(const Transform &pose);
  /// Teleports the body and keeps its rotation and velocities.
  void set_position(Vec3 position);
  /// Gives a kinematic body the velocity that takes it to `target` in `seconds`.
  void move_to(const Transform &target, f32 seconds);

  Motion motion() const;
  /// Teleports the body and replaces its velocities.
  void set_motion(const Motion &motion);

  Vec3 to_world(Vec3 local_point) const;
  Vec3 to_local(Vec3 world_point) const;

  /// Velocity of the centre of mass.
  Vec3 linear_velocity() const;
  void set_linear_velocity(Vec3 velocity);
  Vec3 angular_velocity() const;
  void set_angular_velocity(Vec3 velocity);
  Vec3 velocity_at(Vec3 world_point) const;

  // Forces and torques act during the next step and are then cleared. Impulses change the velocity at once.
  void apply_force(Vec3 force);
  void apply_force_at(Vec3 force, Vec3 world_point);
  void apply_torque(Vec3 torque);
  void apply_impulse(Vec3 impulse);
  void apply_impulse_at(Vec3 impulse, Vec3 world_point);
  void apply_angular_impulse(Vec3 impulse);
  Vec3 pending_force() const;
  Vec3 pending_torque() const;
  void clear_forces();

  f32 mass() const;
  /// Centre of mass in world space.
  Vec3 center_of_mass() const;
  /// Mass properties in body space.
  MassProperties mass_properties() const;
  /// Replaces the mass computed from the colliders until reset_mass_properties().
  void set_mass_properties(const MassProperties &properties);
  /// Scales the mass computed from the colliders to `mass`.
  void set_mass(f32 mass);
  void reset_mass_properties();

  f32 linear_damping() const;
  void set_linear_damping(f32 damping);
  f32 angular_damping() const;
  void set_angular_damping(f32 damping);
  f32 gravity_scale() const;
  void set_gravity_scale(f32 scale);

  AxisLock locks() const;
  void set_locks(AxisLock locks);

  bool is_bullet() const;
  void set_bullet(bool enabled);

  bool is_awake() const;
  void wake();
  /// Puts the body and everything it touches to sleep.
  void sleep();
  bool can_sleep() const;
  void set_can_sleep(bool enabled);

  /// A disabled body keeps its state but takes no part in simulation or queries.
  bool is_enabled() const;
  void set_enabled(bool enabled);

  Collider add_collider(const ColliderOptions &options);
  Array<Collider> colliders() const;
  Array<Joint> joints() const;
  Aabb bounds() const;
  bool contains(Vec3 world_point) const;

  UserData user_data() const;
  void set_user_data(UserData data);

  void destroy();

private:
  friend struct WorldImpl;

  Body(WorldImpl *world, u32 index, u32 generation) : world_(world), index_(index), generation_(generation)
  {
  }

  WorldImpl *world_ = nullptr;
  u32 index_ = 0;
  u32 generation_ = 0;
};

} // namespace tumble
