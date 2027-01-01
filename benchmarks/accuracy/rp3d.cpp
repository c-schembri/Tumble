// ReactPhysics3D uses <chrono> without including it.
#include <chrono>
#include <reactphysics3d/reactphysics3d.h>
#include <cmath>
#include <cstdio>
#include <vector>

// Reproduces the ReactPhysics3D errors that docs/CRITIQUE.md describes: prints what it does next to what physics
// expects. tumble.cpp runs the same scenes on Tumble.
using namespace reactphysics3d;

static constexpr float time_step = 1.0f / 60;

// Everything lives until the program ends.
static PhysicsCommon &common()
{
  static PhysicsCommon instance;
  return instance;
}

static PhysicsWorld &make_world(const Vector3 &gravity = {0, -9.81f, 0}, bool sleeping = false)
{
  PhysicsWorld::WorldSettings settings;
  settings.gravity = gravity;
  settings.isSleepingEnabled = sleeping;
  return *common().createPhysicsWorld(settings);
}

static ConvexMesh *make_hull(const std::vector<Vector3> &points)
{
  std::vector<Message> messages;
  const VertexArray vertices(
    points.data(),
    sizeof(Vector3),
    uint32(points.size()),
    VertexArray::DataType::VERTEX_FLOAT_TYPE);
  return common().createConvexMesh(vertices, messages);
}

static Transform pose_at(const Vector3 &position)
{
  return {position, Quaternion::identity()};
}

static Collider &add_collider(RigidBody &body, CollisionShape *shape, const Transform &pose = Transform::identity())
{
  Collider &collider = *body.addCollider(shape, pose);
  collider.getMaterial().setFrictionCoefficient(0.5f);
  collider.getMaterial().setBounciness(0);
  return collider;
}

static RigidBody &add_body(PhysicsWorld &world, const Transform &pose, CollisionShape *shape)
{
  RigidBody &body = *world.createRigidBody(pose);
  add_collider(body, shape);
  body.updateMassPropertiesFromColliders();
  body.setLinearDamping(0);
  body.setAngularDamping(0);
  return body;
}

static RigidBody &add_static(PhysicsWorld &world, const Transform &pose, CollisionShape *shape)
{
  RigidBody &body = *world.createRigidBody(pose);
  body.setType(BodyType::STATIC);
  add_collider(body, shape);
  return body;
}

static RigidBody &add_ground(PhysicsWorld &world)
{
  return add_static(world, pose_at({0, -1, 0}), common().createBoxShape({100, 1, 100}));
}

static void simulate(PhysicsWorld &world, int steps)
{
  for (int i = 0; i < steps; i++) {
    world.update(time_step);
  }
}

static int count_contact_points(PhysicsWorld &world, RigidBody &a, RigidBody &b)
{
  struct Counter : CollisionCallback {
    int count = 0;

    void onContact(const CallbackData &data) override
    {
      for (uint32 i = 0; i < data.getNbContactPairs(); i++) {
        count += int(data.getContactPair(i).getNbContactPoints());
      }
    }
  };

  Counter counter;
  world.testCollision(&a, &b, counter);
  return counter.count;
}

static void show_compound_inertia()
{
  PhysicsWorld &world = make_world({0, 0, 0});
  RigidBody &dumbbell = *world.createRigidBody(Transform::identity());
  SphereShape *const sphere = common().createSphereShape(1);
  for (const float side : {-1.0f, 1.0f}) {
    add_collider(dumbbell, sphere, pose_at({2 * side, 2 * side, 0})).getMaterial().setMassDensity(1);
  }
  dumbbell.updateMassPropertiesFromColliders();
  dumbbell.setAngularDamping(0);

  const float sphere_mass = 4.18879f;
  const float inertia = 2 * 0.4f * sphere_mass;
  dumbbell.applyWorldTorque(Vector3(0.70710678f, 0.70710678f, 0) * inertia / time_step);
  world.update(time_step);
  std::printf(
    "[inertia]   dumbbell spun about its own axis: expected 1.000 rad/s, got %.3f\n",
    dumbbell.getAngularVelocity().length());
}

static void show_hull_center_of_mass()
{
  ConvexMesh *const tetrahedron = make_hull({{0, 0, 0}, {4, 0, 0}, {0, 4, 0}, {0, 0, 4}});
  const RigidBody &body = add_body(make_world(), Transform::identity(), common().createConvexMeshShape(tetrahedron));
  const Vector3 center = body.getLocalCenterOfMass();
  std::printf(
    "[com]       tetrahedron centroid: expected (1, 1, 1), got (%.2f, %.2f, %.2f)\n",
    center.x,
    center.y,
    center.z);
}

static void show_scaled_hull()
{
  ConvexMesh *const cube = make_hull(
    {{-1, -1, -1}, {1, -1, -1}, {-1, 1, -1}, {1, 1, -1}, {-1, -1, 1}, {1, -1, 1}, {-1, 1, 1}, {1, 1, 1}});
  RigidBody &body = add_static(make_world(), Transform::identity(), common().createConvexMeshShape(cube, {5, 1, 1}));
  RaycastInfo info;
  const bool is_hit = body.raycast(Ray({3, 10, 0}, {3, -10, 0}), info);
  const bool is_inside = body.testPointInside({3, 0, 0});
  std::printf(
    "[scale]     cube hull scaled x5, ray and point at x = 3: expected hit, inside, got %s, %s\n",
    is_hit ? "hit" : "miss",
    is_inside ? "inside" : "outside");
}

static void show_twist_friction()
{
  // The library limits the torque as if every contact were a metre wide.
  PhysicsWorld &world = make_world();
  add_ground(world);
  const float size = 0.05f;
  RigidBody &box = add_body(world, pose_at({0, size, 0}), common().createBoxShape({size, size, size}));
  simulate(world, 60);
  box.setAngularVelocity({0, 30, 0});
  int steps = 0;
  while (box.getAngularVelocity().length() > 0.5f && steps < 600) {
    world.update(time_step);
    steps++;
  }

  // Under even pressure the mean lever arm of a square area is 0.765 times half its side.
  const float deceleration = 0.5f * 9.81f * 0.765f * size / (2.0f / 3 * size * size);
  std::printf(
    "[twist]     10 cm box spinning at 30 rad/s: expected to stop after ~%.0f steps, got %d\n",
    30 / deceleration / time_step,
    steps);
}

static void show_gyroscopic_motion()
{
  PhysicsWorld &world = make_world({0, 0, 0});
  RigidBody &plate = add_body(world, Transform::identity(), common().createBoxShape({1.5f, 0.5f, 0.1f}));
  plate.setAngularVelocity({0.01f, 5, 0.01f});
  const auto momentum = [&] {
    const Matrix3x3 rotation = plate.getTransform().getOrientation().getMatrix();
    const Vector3 local_velocity = rotation.getTranspose() * plate.getAngularVelocity();
    return rotation * (plate.getLocalInertiaTensor() * local_velocity);
  };
  const Vector3 start = momentum();
  float lowest = 1;
  float worst_error = 0;
  for (int i = 0; i < 1200; i++) {
    world.update(time_step);
    const Vector3 up = plate.getTransform().getOrientation() * Vector3(0, 1, 0);
    lowest = std::fmin(lowest, up.y);
    worst_error = std::fmax(worst_error, (momentum() - start).length() / start.length());
  }
  std::printf(
    "[gyro]      spin about the middle axis: expected flips (up.y = -1.00), got %.2f; momentum error %.2f%%\n",
    lowest,
    worst_error * 100);
}

static void show_tunneling()
{
  PhysicsWorld &world = make_world({0, 0, 0});
  add_static(world, Transform::identity(), common().createBoxShape({0.1f, 5, 5}));
  RigidBody &ball = add_body(world, pose_at({-5, 0, 0}), common().createSphereShape(0.1f));
  ball.setLinearVelocity({50, 0, 0});
  simulate(world, 60);
  std::printf(
    "[ccd]       10 cm ball at 50 m/s against a 20 cm wall: expected x < 0, got x = %.1f\n",
    ball.getTransform().getPosition().x);
}

static void show_lying_capsule()
{
  // 4 m long and tilted by 2 mm.
  const float half_angle = (1.5707963f + 0.0005f) * 0.5f;
  const Quaternion rotation(0, 0, std::sin(half_angle), std::cos(half_angle));
  PhysicsWorld &world = make_world();
  RigidBody &ground = add_ground(world);
  RigidBody &capsule = add_body(world, {{0, 0.495f, 0}, rotation}, common().createCapsuleShape(0.5f, 4));
  std::printf(
    "[capsule]   lying capsule, both ends 4-6 mm deep: expected 2 contacts, got %d\n",
    count_contact_points(world, capsule, ground));
}

static void show_small_shapes()
{
  // GJK treats support points closer than 1 cm as identical.
  constexpr int pose_count = 2000;
  for (const float size : {0.008f, 0.025f, 0.05f, 0.1f, 0.5f}) {
    PhysicsWorld &world = make_world();
    RigidBody &cube = add_static(world, Transform::identity(), common().createBoxShape({size, size, size}));
    RigidBody &ball = add_body(world, Transform::identity(), common().createSphereShape(size * 0.5f));
    const auto nearest_on_cube = [&](float coordinate) {
      return std::fmax(-size, std::fmin(size, coordinate));
    };
    int tested_count = 0;
    int wrong_count = 0;
    for (int i = 0; i < pose_count; i++) {
      const float angle = float(i) * 2.39996f;
      const float y = 1 - 2 * (float(i) + 0.5f) / pose_count;
      const float ring_radius = std::sqrt(1 - y * y);
      const Vector3 direction(ring_radius * std::cos(angle), y, ring_radius * std::sin(angle));
      const Vector3 center = direction * (size * (1.25f + float(i * 7 % 100) / 100));
      const Vector3 nearest(nearest_on_cube(center.x), nearest_on_cube(center.y), nearest_on_cube(center.z));
      const float gap = (center - nearest).length() - size * 0.5f;
      const bool is_grazing = std::fabs(gap) < 0.02f * size;
      if (is_grazing) {
        continue;
      }

      tested_count++;
      ball.setTransform(pose_at(center));
      const bool is_touching = count_contact_points(world, ball, cube) > 0;
      wrong_count += is_touching != (gap < 0);
    }
    std::printf(
      "[scale-eps] sphere against a %.1f cm cube in %d poses: expected 0 wrong answers, got %d (%.0f%%)\n",
      size * 200,
      tested_count,
      wrong_count,
      100.0f * float(wrong_count) / float(tested_count));
  }
}

static void show_stack(int height, bool sleeping)
{
  PhysicsWorld &world = make_world({0, -9.81f, 0}, sleeping);
  add_ground(world);
  BoxShape *const cube = common().createBoxShape({0.5f, 0.5f, 0.5f});
  RigidBody *top = nullptr;
  for (int i = 0; i < height; i++) {
    top = &add_body(world, pose_at({0, 0.5f + float(i), 0}), cube);
  }
  simulate(world, 1200);
  const Vector3 position = top->getTransform().getPosition();
  std::printf(
    "[stack]     %d boxes for 20 s: expected top y = %.1f, got %.2f, drift %.4f m (sleeping %s)\n",
    height,
    float(height) - 0.5f,
    position.y,
    std::hypot(position.x, position.z),
    sleeping ? "on" : "off");
}

int main()
{
  std::printf("ReactPhysics3D %s\n", RP3D_VERSION.c_str());
  show_compound_inertia();
  show_hull_center_of_mass();
  show_scaled_hull();
  show_twist_friction();
  show_gyroscopic_motion();
  show_tunneling();
  show_lying_capsule();
  show_small_shapes();
  for (const bool sleeping : {false, true}) {
    show_stack(10, sleeping);
    show_stack(20, sleeping);
  }
}
