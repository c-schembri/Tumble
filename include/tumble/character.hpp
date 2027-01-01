#pragma once

#include <tumble/query.hpp>

namespace tumble {

/// The size and abilities of a walking character, an upright capsule.
struct CharacterOptions {
  f32 radius = 0.3f;
  /// From the soles to the top of the head.
  f32 height = 1.8f;
  /// The steepest ground that carries the character. Anything steeper acts like a wall.
  f32 max_slope = radians(45.0f);
  /// The highest stair or curb it walks up without jumping.
  f32 step_height = 0.3f;
  /// How far it follows ground that falls away, such as stairs going down, instead of leaving it.
  f32 ground_snap = 0.3f;
  /// Unit vector against gravity.
  Vec3 up{0, 1, 0};
  /// What gets in its way.
  QueryFilter filter{};
};

/// Where a character is and how it moves. A plain value: copy it to save, send or replay it.
struct CharacterState {
  /// The point between the soles.
  Vec3 position{};
  /// Set this before each move, including gravity. Moves take away what the surroundings stopped.
  Vec3 velocity{};
  /// The next members describe the last move.
  bool on_ground = false;
  bool hit_ceiling = false;
  /// Horizontal unit vector out of a wall that stopped the character, else zero.
  Vec3 wall_normal{};
  /// Valid only on the ground, like the members below.
  Vec3 ground_normal{};
  /// How fast the ground moves below the character. Add it to `velocity` to ride along.
  Vec3 ground_velocity{};
  Collider ground{};
};

} // namespace tumble
