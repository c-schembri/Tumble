#pragma once

#include "world/constraint_graph.hpp"
#include "world/records.hpp"
#include <cstddef>

// The constraint solver works on groups of eight bodies, contact manifolds or joints. Groups of one color share no
// dynamic body, so threads may solve them at the same time.
namespace tumble {

struct WorldImpl;

/// How a constraint corrects its error, like a damped spring that is stable at any step size.
struct Softness {
  f32 bias_rate;
  f32 mass_scale;
  f32 impulse_scale;

  static constexpr Softness rigid()
  {
    return {0, 1, 0};
  }

  /// `frequency` is in Hz and `damping` is 1 when critically damped.
  static Softness spring(f32 frequency, f32 damping, f32 substep)
  {
    if (frequency <= 0) {
      return rigid();
    }

    const f32 angular_frequency = 2 * pi * frequency;
    const f32 a = 2 * damping + substep * angular_frequency;
    const f32 b = substep * angular_frequency * a;
    return {angular_frequency / a, b / (1 + b), 1 / (1 + b)};
  }
};

struct StepContext {
  // In seconds.
  f32 substep;
  f32 inv_substep;
  Softness contact_softness;
  Softness joint_softness;
  f32 max_push_speed;
};

/// Raw memory for the groups, whose layout only their own source file knows.
struct alignas(64) SolverBlock {
  std::byte bytes[64];

  // Leaves the memory uninitialized, also when an array grows.
  SolverBlock()
  {
  }
};

struct SolverMemory {
  Array<SolverBlock> bodies;
  Array<SolverBlock> contacts;
  Array<SolverBlock> joints;
  // Joints of one color and type next to each other.
  Array<i32> joint_order;
};

enum class SolvePass : u8 {
  /// Corrects position errors too.
  with_bias,
  /// Removes the velocity that the correction added.
  relax
};

// Bodies. `states` in these functions is the state of the first body in the first group and is padded to whole groups.
struct BodyGroup;
std::size_t body_group_size();
void prepare_bodies(
  const WorldImpl &world,
  std::span<const i32> bodies,
  BodyGroup &group,
  BodyState *states,
  const StepContext &context);
void integrate_velocities(const BodyGroup *groups, i32 count, BodyState *states);
void integrate_poses(const BodyGroup *groups, i32 count, BodyState *states, f32 substep);

// Contacts. `states` in the functions for contacts and joints holds the states of all bodies.
struct ContactGroup;
std::size_t contact_group_size();
/// Returns whether any contact of the group is bouncy.
bool prepare_contacts(const WorldImpl &world, std::span<const ManifoldRef> manifolds, ContactGroup &group);
void warm_start_contacts(const ContactGroup *groups, i32 count, BodyState *states);
void solve_contacts(ContactGroup *groups, i32 count, BodyState *states, const StepContext &context, SolvePass pass);
void restitute_contacts(ContactGroup *groups, i32 count, BodyState *states, f32 threshold);
void store_contacts(WorldImpl &world, std::span<const ManifoldRef> manifolds, const ContactGroup &group);

// Joints. Those of one group have the same type.
struct JointGroup;
std::size_t joint_group_size();
void prepare_joints(WorldImpl &world, std::span<const i32> joints, JointGroup &group, const StepContext &context);
void warm_start_joints(JointGroup *groups, i32 count, BodyState *states, f32 substep);
void solve_joints(JointGroup *groups, i32 count, BodyState *states, const StepContext &context, SolvePass pass);
void finish_joints(JointGroup *groups, i32 count, BodyState *states, const StepContext &context);

} // namespace tumble
