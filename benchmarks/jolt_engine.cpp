#include "jolt_engine.hpp"
#include <Jolt/Core/Factory.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Constraints/DistanceConstraint.h>
#include <Jolt/Physics/Constraints/FixedConstraint.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>
#include <Jolt/Physics/Constraints/SwingTwistConstraint.h>
#include <Jolt/RegisterTypes.h>
#include <cstdio>
#include <cstdlib>

namespace benchmarks {
namespace {

constexpr JPH::ObjectLayer fixed_layer = 0;
constexpr JPH::ObjectLayer moving_layer = 1;
constexpr u32 layer_count = 2;

void initialize_jolt()
{
  static const bool is_initialized = [] {
    JPH::RegisterDefaultAllocator();
    JPH::Factory::sInstance = new JPH::Factory;
    JPH::RegisterTypes();
    return true;
  }();
  (void)is_initialized;
}

// The allocators of Jolt have to exist before any member of JoltEngine does.
JPH::uint initialized_layer_count()
{
  initialize_jolt();
  return layer_count;
}

JPH::Vec3 convert(Vec3 v)
{
  return {v.x, v.y, v.z};
}

JPH::Quat convert(Quat q)
{
  return {q.x, q.y, q.z, q.w};
}

JPH::EMotionType convert(BodyType type)
{
  switch (type) {
  case BodyType::static_body:
    return JPH::EMotionType::Static;
  case BodyType::kinematic_body:
    return JPH::EMotionType::Kinematic;
  case BodyType::dynamic_body:
    break;
  }
  return JPH::EMotionType::Dynamic;
}

JoltEngine::Shape create(const JPH::ShapeSettings &settings)
{
  const JPH::ShapeSettings::ShapeResult result = settings.Create();
  if (result.HasError()) {
    std::fprintf(stderr, "Jolt: %s\n", result.GetError().c_str());
    std::exit(1);
  }
  return result.Get();
}

} // namespace

JoltEngine::JoltEngine(i32 threads, bool sleeping)
    : broad_phase_layers_(initialized_layer_count(), layer_count), layer_pairs_(layer_count),
      temporary_memory_(128 * 1024 * 1024), jobs_(JPH::cMaxPhysicsJobs, JPH::cMaxPhysicsBarriers, threads - 1),
      can_sleep_(sleeping)
{
  broad_phase_layers_.MapObjectToBroadPhaseLayer(fixed_layer, JPH::BroadPhaseLayer(0));
  broad_phase_layers_.MapObjectToBroadPhaseLayer(moving_layer, JPH::BroadPhaseLayer(1));
  layer_pairs_.EnableCollision(fixed_layer, moving_layer);
  layer_pairs_.EnableCollision(moving_layer, moving_layer);
  broad_phase_filter_ = std::make_unique<JPH::ObjectVsBroadPhaseLayerFilterTable>(
    broad_phase_layers_,
    layer_count,
    layer_pairs_,
    layer_count);
  system_.Init(65536, 0, 262144, 131072, broad_phase_layers_, *broad_phase_filter_, layer_pairs_);
}

JoltEngine::Shape JoltEngine::make_shape(ShapeKind kind)
{
  initialize_jolt();
  switch (kind) {
  case ShapeKind::sphere:
    return new JPH::SphereShape(0.5f);
  case ShapeKind::capsule:
    return new JPH::CapsuleShape(0.35f, 0.3f);
  case ShapeKind::box:
    return new JPH::BoxShape({0.5f, 0.4f, 0.45f});
  default: {
    JPH::Array<JPH::Vec3> points;
    for (const Vec3 &point : sphere_points(20, 0.5f)) {
      points.push_back(convert(point));
    }
    return create(JPH::ConvexHullShapeSettings(points));
  }
  }
}

JoltEngine::Shape JoltEngine::make_box(Vec3 half_extents)
{
  return new JPH::BoxShape(convert(half_extents));
}

JoltEngine::Shape JoltEngine::make_trunk()
{
  return new JPH::CapsuleShape(2, 0.3f);
}

JoltEngine::Shape JoltEngine::make_mesh(const Surface &surface)
{
  JPH::VertexList vertices;
  for (const Vec3 &vertex : surface.vertices) {
    vertices.push_back({vertex.x, vertex.y, vertex.z});
  }
  JPH::IndexedTriangleList triangles;
  for (std::size_t i = 0; i < surface.indices.size(); i += 3) {
    triangles.push_back({surface.indices[i], surface.indices[i + 1], surface.indices[i + 2], 0});
  }
  return create(JPH::MeshShapeSettings(std::move(vertices), std::move(triangles)));
}

JoltEngine::Shape JoltEngine::make_height_field(const Surface &surface)
{
  // The number of samples has to be a multiple of the block size, which is 2.
  const i32 samples = surface.samples_per_side;
  const i32 padded = (samples + 1) / 2 * 2;
  std::vector<f32> heights(std::size_t(padded * padded), JPH::HeightFieldShapeConstants::cNoCollisionValue);
  for (i32 z = 0; z < samples; z++) {
    for (i32 x = 0; x < samples; x++) {
      heights[std::size_t(z * padded + x)] = surface.heights[std::size_t(z * samples + x)];
    }
  }
  const f32 half_width = f32(samples - 1) * 0.5f * surface.cell_size;
  return create(
    JPH::HeightFieldShapeSettings(
      heights.data(),
      {-half_width, 0, -half_width},
      {surface.cell_size, 1, surface.cell_size},
      JPH::uint32(padded)));
}

JoltEngine::Body JoltEngine::add_body(const Shape &shape, Vec3 position, const BodySettings &settings)
{
  const bool is_fixed = settings.type == BodyType::static_body;
  JPH::BodyCreationSettings body(
    shape,
    convert(position),
    convert(settings.rotation),
    convert(settings.type),
    is_fixed ? fixed_layer : moving_layer);
  body.mFriction = settings.friction;
  body.mAllowSleeping = can_sleep_;
  body.mIsSensor = settings.trigger;
  body.mCollideKinematicVsNonDynamic = settings.trigger;
  has_new_bodies_ = true;
  return system_.GetBodyInterfaceNoLock().CreateAndAddBody(
    body,
    is_fixed ? JPH::EActivation::DontActivate : JPH::EActivation::Activate);
}

void JoltEngine::add_joint(JointKind kind, Body a, Body b, Vec3 anchor)
{
  JPH::BodyInterface &bodies = system_.GetBodyInterfaceNoLock();
  const JPH::Vec3 z = JPH::Vec3::sAxisZ();
  const JPH::Vec3 y = JPH::Vec3::sAxisY();
  const JPH::Vec3 x = JPH::Vec3::sAxisX();
  switch (kind) {
  case JointKind::ball: {
    JPH::PointConstraintSettings settings;
    settings.SetEmbedded();
    settings.mPoint1 = convert(anchor);
    settings.mPoint2 = convert(anchor);
    system_.AddConstraint(bodies.CreateConstraint(&settings, a, b));
    break;
  }
  case JointKind::ball_with_cone: {
    JPH::SwingTwistConstraintSettings settings;
    settings.SetEmbedded();
    settings.mPosition1 = convert(anchor);
    settings.mPosition2 = convert(anchor);
    settings.mTwistAxis1 = x;
    settings.mTwistAxis2 = x;
    settings.mPlaneAxis1 = y;
    settings.mPlaneAxis2 = y;
    settings.mNormalHalfConeAngle = 0.3f;
    settings.mPlaneHalfConeAngle = 0.3f;
    settings.mTwistMinAngle = -JPH::JPH_PI;
    settings.mTwistMaxAngle = JPH::JPH_PI;
    system_.AddConstraint(bodies.CreateConstraint(&settings, a, b));
    break;
  }
  case JointKind::hinge:
  case JointKind::driven_hinge: {
    JPH::HingeConstraintSettings settings;
    settings.SetEmbedded();
    settings.mPoint1 = convert(anchor);
    settings.mPoint2 = convert(anchor);
    settings.mHingeAxis1 = z;
    settings.mHingeAxis2 = z;
    settings.mNormalAxis1 = x;
    settings.mNormalAxis2 = x;
    const bool is_driven = kind == JointKind::driven_hinge;
    if (is_driven) {
      settings.mLimitsMin = -0.3f;
      settings.mLimitsMax = 0.3f;
      settings.mMotorSettings.SetTorqueLimit(50);
    }
    JPH::TwoBodyConstraint *const joint = bodies.CreateConstraint(&settings, a, b);
    if (is_driven) {
      auto *const hinge = static_cast<JPH::HingeConstraint *>(joint);
      hinge->SetMotorState(JPH::EMotorState::Velocity);
      hinge->SetTargetAngularVelocity(1);
    }
    system_.AddConstraint(joint);
    break;
  }
  case JointKind::slider:
  case JointKind::driven_slider: {
    JPH::SliderConstraintSettings settings;
    settings.SetEmbedded();
    settings.mPoint1 = convert(anchor);
    settings.mPoint2 = convert(anchor);
    settings.SetSliderAxis(y);
    const bool is_driven = kind == JointKind::driven_slider;
    if (is_driven) {
      settings.mLimitsMin = -0.2f;
      settings.mLimitsMax = 0.2f;
      settings.mMotorSettings.SetForceLimit(50);
    }
    JPH::TwoBodyConstraint *const joint = bodies.CreateConstraint(&settings, a, b);
    if (is_driven) {
      auto *const slider = static_cast<JPH::SliderConstraint *>(joint);
      slider->SetMotorState(JPH::EMotorState::Velocity);
      slider->SetTargetVelocity(1);
    }
    system_.AddConstraint(joint);
    break;
  }
  case JointKind::fixed: {
    JPH::FixedConstraintSettings settings;
    settings.SetEmbedded();
    settings.mPoint1 = convert(anchor);
    settings.mPoint2 = convert(anchor);
    system_.AddConstraint(bodies.CreateConstraint(&settings, a, b));
    break;
  }
  case JointKind::distance: {
    JPH::DistanceConstraintSettings settings;
    settings.SetEmbedded();
    settings.mPoint1 = convert(position_of(a));
    settings.mPoint2 = convert(position_of(b));
    system_.AddConstraint(bodies.CreateConstraint(&settings, a, b));
    break;
  }
  }
}

void JoltEngine::step()
{
  if (has_new_bodies_) {
    system_.OptimizeBroadPhase();
    has_new_bodies_ = false;
  }
  system_.Update(time_step, 1, &temporary_memory_, &jobs_);
}

Vec3 JoltEngine::position_of(Body body) const
{
  const JPH::RVec3 position = system_.GetBodyInterfaceNoLock().GetPosition(body);
  return {f32(position.GetX()), f32(position.GetY()), f32(position.GetZ())};
}

void JoltEngine::set_velocity(Body body, Vec3 velocity)
{
  system_.GetBodyInterfaceNoLock().SetLinearVelocity(body, convert(velocity));
}

void JoltEngine::set_spin(Body body, Vec3 velocity)
{
  system_.GetBodyInterfaceNoLock().SetAngularVelocity(body, convert(velocity));
}

f32 JoltEngine::raycast(Vec3 from, Vec3 to) const
{
  JPH::RayCastResult hit;
  system_.GetNarrowPhaseQueryNoLock().CastRay(JPH::RRayCast(convert(from), convert(to - from)), hit);
  return std::min(hit.mFraction, 1.0f);
}

bool JoltEngine::is_blocked(Vec3 from, Vec3 to) const
{
  JPH::AnyHitCollisionCollector<JPH::CastRayCollector> collector;
  const JPH::RRayCast ray(convert(from), convert(to - from));
  system_.GetNarrowPhaseQueryNoLock().CastRay(ray, {}, collector);
  return collector.HadHit();
}

// The size and abilities of CharacterOptions.
void JoltEngine::add_character(Vec3 position)
{
  JPH::CharacterVirtualSettings settings;
  settings.SetEmbedded();
  settings.mShape = new JPH::CapsuleShape(0.6f, 0.3f);
  settings.mShapeOffset = {0, 0.9f, 0};
  settings.mMaxSlopeAngle = JPH::DegreesToRadians(45);
  characters_.push_back(new JPH::CharacterVirtual(&settings, convert(position), JPH::Quat::sIdentity(), &system_));
}

Vec3 JoltEngine::character_position(std::size_t index) const
{
  const JPH::RVec3 position = characters_[index]->GetPosition();
  return {f32(position.GetX()), f32(position.GetY()), f32(position.GetZ())};
}

void JoltEngine::move_characters(const std::vector<Vec3> &velocities)
{
  const JPH::Vec3 gravity = system_.GetGravity();
  JPH::CharacterVirtual::ExtendedUpdateSettings settings;
  settings.mStickToFloorStepDown = {0, -0.3f, 0};
  settings.mWalkStairsStepUp = {0, 0.3f, 0};
  for (std::size_t i = 0; i < characters_.size(); i++) {
    JPH::CharacterVirtual &character = *characters_[i];
    const bool is_on_ground = character.GetGroundState() == JPH::CharacterVirtual::EGroundState::OnGround;
    const f32 falling = is_on_ground ? 0 : character.GetLinearVelocity().GetY();
    character.SetLinearVelocity(convert(velocities[i]) + JPH::Vec3(0, falling, 0) + gravity * time_step);
    character.ExtendedUpdate(
      time_step,
      gravity,
      settings,
      system_.GetDefaultBroadPhaseLayerFilter(moving_layer),
      system_.GetDefaultLayerFilter(moving_layer),
      {},
      {},
      temporary_memory_);
  }
}

} // namespace benchmarks
