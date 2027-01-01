#pragma once

#include <tumble/body.hpp>

// Anchors and axes in the options below are in world space. Leave `b` empty to attach `a` to the world.
namespace tumble {

struct Range {
  f32 min = 0;
  f32 max = 0;
};

/// Drives a joint at `speed` using at most `max_force`, in N or in N m for a hinge.
struct Motor {
  f32 speed = 0;
  f32 max_force = 0;
};

/// Pulls a joint towards `target` like a damped spring.
struct Spring {
  f32 target = 0;
  /// In Hz.
  f32 frequency = 1;
  /// 1 is critically damped.
  f32 damping = 1;
};

/// Glues two bodies together.
struct FixedJointOptions {
  Body a{};
  Body b{};
  Vec3 anchor{};
  bool collide_connected = false;
};

/// Holds two points together and leaves the rotation free.
struct BallJointOptions {
  Body a{};
  Body b{};
  Vec3 anchor{};
  /// Axis of the cone and of the twist.
  Vec3 axis{0, 1, 0};
  /// Largest angle between the axes of the two bodies, in radians.
  std::optional<f32> cone_limit{};
  /// Allowed rotation around the axis, in radians.
  std::optional<Range> twist_limit{};
  bool collide_connected = false;
};

/// Leaves only the rotation around one axis free.
struct HingeJointOptions {
  Body a{};
  Body b{};
  Vec3 anchor{};
  Vec3 axis{0, 1, 0};
  /// In radians, relative to the initial pose. Not limited to one turn.
  std::optional<Range> limits{};
  std::optional<Motor> motor{};
  std::optional<Spring> spring{};
  bool collide_connected = false;
};

/// Leaves only the movement along one axis free.
struct SliderJointOptions {
  Body a{};
  Body b{};
  Vec3 anchor{};
  Vec3 axis{1, 0, 0};
  /// In metres, relative to the initial pose.
  std::optional<Range> limits{};
  std::optional<Motor> motor{};
  std::optional<Spring> spring{};
  bool collide_connected = false;
};

/// Keeps two points a certain distance apart.
struct DistanceJointOptions {
  Body a{};
  Body b{};
  Vec3 anchor_a{};
  Vec3 anchor_b{};
  /// Without limits or a spring the joint is a rigid rod of the initial length. {0, length} makes a rope.
  std::optional<Range> limits{};
  std::optional<Spring> spring{};
  bool collide_connected = true;
};

enum class JointType : u8 {
  fixed,
  ball,
  hinge,
  slider,
  distance
};

/// A handle to a joint. The rules of Collider apply, and settings must suit the type of the joint.
class Joint {
public:
  Joint() = default;

  bool is_valid() const;

  explicit operator bool() const
  {
    return is_valid();
  }

  bool operator==(const Joint &) const = default;

  u32 index() const
  {
    return index_;
  }

  JointType type() const;
  Body body_a() const;
  /// Empty when the joint is attached to the world.
  Body body_b() const;

  /// Anchors in world space.
  Vec3 anchor_a() const;
  Vec3 anchor_b() const;

  /// The angle of a hinge in radians, counting full turns; the translation of a slider; the length of a distance joint;
  /// the cone angle of a ball joint.
  f32 value() const;
  /// Rate of change of value().
  f32 speed() const;

  // Hinge, slider and distance joints have limits, a motor and a spring.
  std::optional<Range> limits() const;
  void set_limits(std::optional<Range> limits);
  std::optional<Motor> motor() const;
  void set_motor(std::optional<Motor> motor);
  std::optional<Spring> spring() const;
  void set_spring(std::optional<Spring> spring);
  /// Only ball joints have a cone.
  void set_cone_limit(std::optional<f32> angle);

  /// The load carried during the last step, acting on body B.
  Vec3 reaction_force() const;
  Vec3 reaction_torque() const;
  f32 motor_force() const;

  bool collides_connected() const;
  void set_collide_connected(bool enabled);

  UserData user_data() const;
  void set_user_data(UserData data);

  void destroy();

private:
  friend struct WorldImpl;

  Joint(WorldImpl *world, u32 index, u32 generation) : world_(world), index_(index), generation_(generation)
  {
  }

  WorldImpl *world_ = nullptr;
  u32 index_ = 0;
  u32 generation_ = 0;
};

} // namespace tumble
