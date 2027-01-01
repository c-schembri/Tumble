#pragma once

#include "harness.hpp"
#include "scene.hpp"
// ReactPhysics3D uses <chrono> without including it.
#include <chrono>
#include <reactphysics3d/reactphysics3d.h>

namespace benchmarks {

namespace rp3d = reactphysics3d;

/// Lets the shared scenes run on ReactPhysics3D. See TumbleEngine.
class Rp3dEngine {
public:
  using Body = rp3d::RigidBody *;
  using Collider = rp3d::Collider *;
  using Joint = rp3d::Joint *;
  using Shape = rp3d::CollisionShape *;

  // It has no threads of its own.
  explicit Rp3dEngine(i32 = 1, bool sleeping = false)
  {
    rp3d::PhysicsWorld::WorldSettings settings;
    settings.gravity = {0, -9.81f, 0};
    settings.isSleepingEnabled = sleeping;
    world_ = common_.createPhysicsWorld(settings);
  }

  Shape make_shape(ShapeKind kind)
  {
    switch (kind) {
    case ShapeKind::sphere:
      return common_.createSphereShape(0.5f);
    case ShapeKind::capsule:
      return common_.createCapsuleShape(0.3f, 0.7f);
    case ShapeKind::box:
      return common_.createBoxShape({0.5f, 0.4f, 0.45f});
    default:
      return common_.createConvexMeshShape(make_convex_mesh(sphere_points(20, 0.5f)));
    }
  }

  Shape make_box(Vec3 half_extents)
  {
    return common_.createBoxShape(convert(half_extents));
  }

  Shape make_trunk()
  {
    return common_.createCapsuleShape(0.3f, 4);
  }

  // Meshes and height fields keep pointers to the arrays of `surface`.
  Shape make_mesh(const Surface &surface)
  {
    return common_.createConcaveMeshShape(make_triangle_mesh(surface));
  }

  Shape make_height_field(const Surface &surface)
  {
    return common_.createHeightFieldShape(
      make_height_data(surface),
      rp3d::Vector3(surface.cell_size, 1, surface.cell_size));
  }

  Body add_body(Shape shape, Vec3 position, const BodySettings &settings = {})
  {
    const Body body = world_->createRigidBody(pose_at(position, settings.rotation));
    body->setType(convert(settings.type));
    const Collider collider = body->addCollider(shape, rp3d::Transform::identity());
    collider->getMaterial().setFrictionCoefficient(settings.friction);
    collider->getMaterial().setBounciness(0);
    collider->getMaterial().setMassDensity(1000);
    if (settings.trigger) {
      collider->setIsTrigger(true);
    }
    if (settings.type == BodyType::dynamic_body) {
      body->updateMassPropertiesFromColliders();
    }
    return body;
  }

  /// It has no distance joint.
  Joint add_joint(JointKind kind, Body a, Body b, Vec3 anchor)
  {
    const rp3d::Vector3 point = convert(anchor);
    const auto create = [&](auto info) {
      info.isCollisionEnabled = false;
      return world_->createJoint(info);
    };
    switch (kind) {
    case JointKind::ball:
      return create(rp3d::BallAndSocketJointInfo(a, b, point));
    case JointKind::ball_with_cone: {
      auto *const joint = static_cast<rp3d::BallAndSocketJoint *>(create(rp3d::BallAndSocketJointInfo(a, b, point)));
      joint->setConeLimitHalfAngle(0.3f);
      joint->enableConeLimit(true);
      return joint;
    }
    case JointKind::hinge:
      return create(rp3d::HingeJointInfo(a, b, point, {0, 0, 1}));
    case JointKind::driven_hinge:
      return create(rp3d::HingeJointInfo(a, b, point, {0, 0, 1}, -0.3f, 0.3f, 1, 50));
    case JointKind::slider:
      return create(rp3d::SliderJointInfo(a, b, point, {0, 1, 0}));
    case JointKind::driven_slider:
      return create(rp3d::SliderJointInfo(a, b, point, {0, 1, 0}, -0.2f, 0.2f, 1, 50));
    default:
      return create(rp3d::FixedJointInfo(a, b, point));
    }
  }

  void step()
  {
    world_->update(time_step);
  }

  void remove(Body body)
  {
    world_->destroyRigidBody(body);
  }

  void remove(Joint joint)
  {
    world_->destroyJoint(joint);
  }

  static Vec3 position_of(Body body)
  {
    const rp3d::Vector3 position = body->getTransform().getPosition();
    return {position.x, position.y, position.z};
  }

  static void move_to(Body body, Vec3 position)
  {
    body->setTransform(pose_at(position));
  }

  static void set_velocity(Body body, Vec3 velocity)
  {
    body->setLinearVelocity(convert(velocity));
  }

  static void set_spin(Body body, Vec3 velocity)
  {
    body->setAngularVelocity(convert(velocity));
  }

  static void apply_force(Body body, Vec3 force)
  {
    body->applyWorldForceAtCenterOfMass(convert(force));
  }

  static Collider collider_of(Body body)
  {
    return body->getCollider(0);
  }

  static bool is_hit(Collider collider, Vec3 from, Vec3 to)
  {
    rp3d::RaycastInfo info;
    return collider->raycast(rp3d::Ray(convert(from), convert(to)), info);
  }

  static bool is_inside(Body body, Vec3 point)
  {
    return body->testPointInside(convert(point));
  }

  f32 raycast(Vec3 from, Vec3 to)
  {
    struct Closest : rp3d::RaycastCallback {
      f32 fraction = 1;

      rp3d::decimal notifyRaycastHit(const rp3d::RaycastInfo &info) override
      {
        fraction = info.hitFraction;
        return fraction;
      }
    };

    Closest closest;
    world_->raycast(rp3d::Ray(convert(from), convert(to)), &closest);
    return closest.fraction;
  }

  bool is_blocked(Vec3 from, Vec3 to)
  {
    struct Any : rp3d::RaycastCallback {
      bool is_hit = false;

      rp3d::decimal notifyRaycastHit(const rp3d::RaycastInfo &) override
      {
        is_hit = true;
        // Stops the query.
        return 0;
      }
    };

    Any any;
    world_->raycast(rp3d::Ray(convert(from), convert(to)), &any);
    return any.is_hit;
  }

  bool overlaps(Body a, Body b)
  {
    return world_->testOverlap(a, b);
  }

  i32 count_contacts(Body a, Body b)
  {
    struct Counter : rp3d::CollisionCallback {
      i32 count = 0;

      void onContact(const CallbackData &data) override
      {
        count += i32(data.getNbContactPairs());
      }
    };

    Counter counter;
    world_->testCollision(a, b, counter);
    return counter.count;
  }

  i32 count_overlaps(Body body)
  {
    struct Counter : rp3d::OverlapCallback {
      i32 count = 0;

      void onOverlap(CallbackData &data) override
      {
        count += i32(data.getNbOverlappingPairs());
      }
    };

    Counter counter;
    world_->testOverlap(body, counter);
    return counter.count;
  }

  void churn_sphere()
  {
    common_.destroySphereShape(common_.createSphereShape(0.5f));
  }

  void churn_capsule()
  {
    common_.destroyCapsuleShape(common_.createCapsuleShape(0.5f, 1));
  }

  void churn_box()
  {
    common_.destroyBoxShape(common_.createBoxShape({1, 1, 1}));
  }

  void churn_hull(const std::vector<Vec3> &points)
  {
    common_.destroyConvexMesh(make_convex_mesh(points));
  }

  void churn_mesh(const Surface &surface)
  {
    rp3d::TriangleMesh *const mesh = make_triangle_mesh(surface);
    common_.destroyConcaveMeshShape(common_.createConcaveMeshShape(mesh));
    common_.destroyTriangleMesh(mesh);
  }

  void churn_height_field(const Surface &surface)
  {
    rp3d::HeightField *const heights = make_height_data(surface);
    common_.destroyHeightFieldShape(common_.createHeightFieldShape(heights));
    common_.destroyHeightField(heights);
  }

private:
  static rp3d::Vector3 convert(Vec3 v)
  {
    return {v.x, v.y, v.z};
  }

  static rp3d::BodyType convert(BodyType type)
  {
    switch (type) {
    case BodyType::static_body:
      return rp3d::BodyType::STATIC;
    case BodyType::kinematic_body:
      return rp3d::BodyType::KINEMATIC;
    case BodyType::dynamic_body:
      break;
    }
    return rp3d::BodyType::DYNAMIC;
  }

  static rp3d::Transform pose_at(Vec3 position, Quat rotation = {})
  {
    return {convert(position), rp3d::Quaternion(rotation.x, rotation.y, rotation.z, rotation.w)};
  }

  rp3d::ConvexMesh *make_convex_mesh(const std::vector<Vec3> &points)
  {
    const rp3d::VertexArray vertices(
      points.data(),
      sizeof(Vec3),
      rp3d::uint32(points.size()),
      rp3d::VertexArray::DataType::VERTEX_FLOAT_TYPE);
    return common_.createConvexMesh(vertices, messages_);
  }

  rp3d::TriangleMesh *make_triangle_mesh(const Surface &surface)
  {
    const rp3d::TriangleVertexArray triangles(
      rp3d::uint32(surface.vertices.size()),
      surface.vertices.data(),
      sizeof(Vec3),
      rp3d::uint32(surface.indices.size() / 3),
      surface.indices.data(),
      3 * sizeof(u32),
      rp3d::TriangleVertexArray::VertexDataType::VERTEX_FLOAT_TYPE,
      rp3d::TriangleVertexArray::IndexDataType::INDEX_INTEGER_TYPE);
    return common_.createTriangleMesh(triangles, messages_);
  }

  rp3d::HeightField *make_height_data(const Surface &surface)
  {
    return common_.createHeightField(
      surface.samples_per_side,
      surface.samples_per_side,
      surface.heights.data(),
      rp3d::HeightField::HeightDataType::HEIGHT_FLOAT_TYPE,
      messages_);
  }

  rp3d::PhysicsCommon common_;
  rp3d::PhysicsWorld *world_ = nullptr;
  std::vector<rp3d::Message> messages_;
};

} // namespace benchmarks
