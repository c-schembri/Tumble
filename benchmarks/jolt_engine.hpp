#pragma once

#include "harness.hpp"
#include "scene.hpp"
// Must come before every other header of Jolt.
#include <Jolt/Jolt.h>

#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyInterface.h>
#include <Jolt/Physics/Character/CharacterVirtual.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayerInterfaceTable.h>
#include <Jolt/Physics/Collision/BroadPhase/ObjectVsBroadPhaseLayerFilterTable.h>
#include <Jolt/Physics/Collision/ObjectLayerPairFilterTable.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <memory>

namespace benchmarks {

/// Lets the shared scenes run on Jolt Physics, with its default settings. See TumbleEngine.
class JoltEngine {
public:
  using Body = JPH::BodyID;
  using Shape = JPH::RefConst<JPH::Shape>;

  explicit JoltEngine(i32 threads = 1, bool sleeping = false);

  static Shape make_shape(ShapeKind kind);
  static Shape make_box(Vec3 half_extents);
  static Shape make_trunk();
  static Shape make_mesh(const Surface &surface);
  static Shape make_height_field(const Surface &surface);

  Body add_body(const Shape &shape, Vec3 position, const BodySettings &settings = {});
  void add_joint(JointKind kind, Body a, Body b, Vec3 anchor);
  void step();

  Vec3 position_of(Body body) const;
  void set_velocity(Body body, Vec3 velocity);
  void set_spin(Body body, Vec3 velocity);

  /// How far along the ray the first hit is.
  f32 raycast(Vec3 from, Vec3 to) const;
  bool is_blocked(Vec3 from, Vec3 to) const;

  void add_character(Vec3 position);
  Vec3 character_position(std::size_t index) const;
  void move_characters(const std::vector<Vec3> &velocities);

  JPH::PhysicsSystem &system()
  {
    return system_;
  }

  JPH::TempAllocator &temporary_memory()
  {
    return temporary_memory_;
  }

private:
  JPH::BroadPhaseLayerInterfaceTable broad_phase_layers_;
  JPH::ObjectLayerPairFilterTable layer_pairs_;
  std::unique_ptr<JPH::ObjectVsBroadPhaseLayerFilterTable> broad_phase_filter_;
  JPH::TempAllocatorImpl temporary_memory_;
  JPH::JobSystemThreadPool jobs_;
  JPH::PhysicsSystem system_;
  std::vector<JPH::Ref<JPH::CharacterVirtual>> characters_;
  bool can_sleep_;
  bool has_new_bodies_ = false;
};

} // namespace benchmarks
