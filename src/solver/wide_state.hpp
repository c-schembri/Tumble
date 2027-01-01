#pragma once

#include "solver/wide_math.hpp"

// Moves the states of eight bodies between memory and registers.
namespace tumble {

struct Velocity8 {
  Vec3x8 linear;
  Vec3x8 angular;
};

/// Movement and rotation since the start of the step.
struct Pose8 {
  Vec3x8 movement;
  Quatx8 turn;
};

inline constexpr i32 consecutive_lanes[8] = {0, 1, 2, 3, 4, 5, 6, 7};
inline constexpr i32 all_lanes = 0xFF;

#if TUMBLE_AVX2

// Each half of a BodyState fills one register. transpose8() turns eight of those into one register per component.
TUMBLE_INLINE Velocity8 gather_velocity(const BodyState *states, const i32 *indices)
{
  __m256 rows[8];
  for (i32 i = 0; i < 8; i++) {
    rows[i] = _mm256_load_ps(&states[indices[i]].linear_velocity.x);
  }
  transpose8(rows);
  return {{rows[0], rows[1], rows[2]}, {rows[4], rows[5], rows[6]}};
}

TUMBLE_INLINE Pose8 gather_pose(const BodyState *states, const i32 *indices)
{
  __m256 rows[8];
  for (i32 i = 0; i < 8; i++) {
    rows[i] = _mm256_load_ps(&states[indices[i]].movement.x);
  }
  transpose8(rows);
  return {{rows[0], rows[1], rows[2]}, {{rows[4], rows[5], rows[6]}, rows[7]}};
}

/// Writes only the lanes whose bit is set in `written_lanes`.
TUMBLE_INLINE void scatter_velocity(BodyState *states, const i32 *indices, i32 written_lanes, const Velocity8 &velocity)
{
  const __m256 zero = _mm256_setzero_ps();
  const Vec3x8 &linear = velocity.linear;
  const Vec3x8 &angular = velocity.angular;
  __m256 rows[8] = {linear.x.v, linear.y.v, linear.z.v, zero, angular.x.v, angular.y.v, angular.z.v, zero};
  transpose8(rows);
  if (written_lanes == all_lanes) {
    for (i32 i = 0; i < 8; i++) {
      _mm256_store_ps(&states[indices[i]].linear_velocity.x, rows[i]);
    }
    return;
  }
  for (i32 i = 0; i < 8; i++) {
    if (written_lanes >> i & 1) {
      _mm256_store_ps(&states[indices[i]].linear_velocity.x, rows[i]);
    }
  }
}

TUMBLE_INLINE void store_pose(BodyState *states, const Pose8 &pose)
{
  const Vec3x8 &movement = pose.movement;
  const Quatx8 &turn = pose.turn;
  __m256 rows[8] =
    {movement.x.v, movement.y.v, movement.z.v, _mm256_setzero_ps(), turn.v.x.v, turn.v.y.v, turn.v.z.v, turn.w.v};
  transpose8(rows);
  for (i32 i = 0; i < 8; i++) {
    _mm256_store_ps(&states[i].movement.x, rows[i]);
  }
}

#else

TUMBLE_INLINE Velocity8 gather_velocity(const BodyState *states, const i32 *indices)
{
  Velocity8 velocity;
  for (i32 i = 0; i < 8; i++) {
    set_lane(velocity.linear, i, states[indices[i]].linear_velocity);
    set_lane(velocity.angular, i, states[indices[i]].angular_velocity);
  }
  return velocity;
}

TUMBLE_INLINE Pose8 gather_pose(const BodyState *states, const i32 *indices)
{
  Pose8 pose;
  for (i32 i = 0; i < 8; i++) {
    set_lane(pose.movement, i, states[indices[i]].movement);
    set_lane(pose.turn, i, states[indices[i]].turn);
  }
  return pose;
}

/// Writes only the lanes whose bit is set in `written_lanes`.
TUMBLE_INLINE void scatter_velocity(BodyState *states, const i32 *indices, i32 written_lanes, const Velocity8 &velocity)
{
  for (i32 i = 0; i < 8; i++) {
    if (written_lanes >> i & 1) {
      states[indices[i]].linear_velocity = get_lane(velocity.linear, i);
      states[indices[i]].angular_velocity = get_lane(velocity.angular, i);
    }
  }
}

TUMBLE_INLINE void store_pose(BodyState *states, const Pose8 &pose)
{
  for (i32 i = 0; i < 8; i++) {
    const Vec3 v = get_lane(pose.turn.v, i);
    states[i].movement = get_lane(pose.movement, i);
    states[i].turn = {v.x, v.y, v.z, lane(pose.turn.w, i)};
  }
}

#endif

TUMBLE_INLINE Velocity8 load_velocity(const BodyState *states)
{
  return gather_velocity(states, consecutive_lanes);
}

TUMBLE_INLINE Pose8 load_pose(const BodyState *states)
{
  return gather_pose(states, consecutive_lanes);
}

TUMBLE_INLINE void store_velocity(BodyState *states, const Velocity8 &velocity)
{
  scatter_velocity(states, consecutive_lanes, all_lanes, velocity);
}

} // namespace tumble
