#pragma once

#include "harness.hpp"
#include "scene.hpp"
#include <cstdlib>

namespace benchmarks {

/// Lets the shared scenes run on Tumble. Rp3dEngine has the same members.
class TumbleEngine {
public:
  using Body = tumble::Body;
  using Collider = tumble::Collider;
  using Joint = tumble::Joint;
  using Shape = tumble::Shape;

  explicit TumbleEngine(i32 threads = 1, bool sleeping = false) : world({.threads = threads, .sleeping = sleeping})
  {
  }

  static Shape make_shape(ShapeKind kind)
  {
    switch (kind) {
    case ShapeKind::sphere:
      return Shape::sphere(0.5f);
    case ShapeKind::capsule:
      return Shape::capsule(0.3f, 0.35f);
    case ShapeKind::box:
      return Shape::box({0.5f, 0.4f, 0.45f});
    default:
      return make_hull(sphere_points(20, 0.5f));
    }
  }

  static Shape make_box(Vec3 half_extents)
  {
    return Shape::box(half_extents);
  }

  static Shape make_trunk()
  {
    return Shape::capsule(0.3f, 2);
  }

  static Shape make_hull(const std::vector<Vec3> &points)
  {
    return valid(Shape::hull(points));
  }

  static Shape make_mesh(const Surface &surface)
  {
    return valid(Shape::mesh(surface.vertices, surface.indices));
  }

  static Shape make_height_field(const Surface &surface)
  {
    return valid(
      Shape::height_field(
        {.columns = surface.samples_per_side,
          .rows = surface.samples_per_side,
          .heights = surface.heights,
          .scale = {surface.cell_size, 1, surface.cell_size}}));
  }

  Body add_body(const Shape &shape, Vec3 position, const BodySettings &settings = {})
  {
    ColliderOptions collider(shape, Material{.friction = settings.friction});
    collider.trigger = settings.trigger;
    return world.create_body({.type = settings.type, .position = position, .rotation = settings.rotation}, collider);
  }

  Joint add_joint(JointKind kind, Body a, Body b, Vec3 anchor)
  {
    switch (kind) {
    case JointKind::ball:
      return world.create_joint(BallJointOptions{.a = a, .b = b, .anchor = anchor});
    case JointKind::ball_with_cone:
      return world.create_joint(
        BallJointOptions{.a = a, .b = b, .anchor = anchor, .axis = {1, 0, 0}, .cone_limit = 0.3f});
    case JointKind::hinge:
      return world.create_joint(HingeJointOptions{.a = a, .b = b, .anchor = anchor, .axis = {0, 0, 1}});
    case JointKind::driven_hinge:
      return world.create_joint(
        HingeJointOptions{
          .a = a,
          .b = b,
          .anchor = anchor,
          .axis = {0, 0, 1},
          .limits = Range{-0.3f, 0.3f},
          .motor = Motor{1, 50}});
    case JointKind::slider:
      return world.create_joint(SliderJointOptions{.a = a, .b = b, .anchor = anchor, .axis = {0, 1, 0}});
    case JointKind::driven_slider:
      return world.create_joint(
        SliderJointOptions{
          .a = a,
          .b = b,
          .anchor = anchor,
          .axis = {0, 1, 0},
          .limits = Range{-0.2f, 0.2f},
          .motor = Motor{1, 50}});
    case JointKind::fixed:
      return world.create_joint(FixedJointOptions{.a = a, .b = b, .anchor = anchor});
    case JointKind::distance:
      break;
    }
    return world.create_joint(DistanceJointOptions{.a = a, .b = b, .anchor_a = a.position(), .anchor_b = b.position()});
  }

  void step()
  {
    world.step(time_step);
  }

  static void remove(Body body)
  {
    body.destroy();
  }

  static void remove(Joint joint)
  {
    joint.destroy();
  }

  static Vec3 position_of(Body body)
  {
    return body.position();
  }

  static void move_to(Body body, Vec3 position)
  {
    body.set_transform({position, {}});
  }

  static void set_velocity(Body body, Vec3 velocity)
  {
    body.set_linear_velocity(velocity);
  }

  static void set_spin(Body body, Vec3 velocity)
  {
    body.set_angular_velocity(velocity);
  }

  static void apply_force(Body body, Vec3 force)
  {
    body.apply_force(force);
  }

  static Collider collider_of(Body body)
  {
    return body.colliders()[0];
  }

  static bool is_hit(const Collider &collider, Vec3 from, Vec3 to)
  {
    return collider.raycast(Ray::between(from, to)).has_value();
  }

  static bool is_inside(Body body, Vec3 point)
  {
    return body.contains(point);
  }

  /// How far along the ray the first hit is.
  f32 raycast(Vec3 from, Vec3 to) const
  {
    const auto hit = world.raycast(Ray::between(from, to));
    return hit ? hit->fraction : 1;
  }

  /// Whether anything is between two points.
  bool is_blocked(Vec3 from, Vec3 to) const
  {
    return world.raycast_any(Ray::between(from, to));
  }

  bool overlaps(Body a, Body b) const
  {
    return world.overlaps(a, b);
  }

  i32 count_contacts(Body a, Body b) const
  {
    return i32(world.collide(a, b).size());
  }

  i32 count_overlaps(Body body) const
  {
    return i32(world.overlap(collider_of(body).shape(), body.transform()).size());
  }

  void add_character(Vec3 position)
  {
    characters_.push_back({.position = position});
  }

  Vec3 character_position(std::size_t index) const
  {
    return characters_[index].position;
  }

  /// `velocities` are horizontal.
  void move_characters(const std::vector<Vec3> &velocities)
  {
    for (std::size_t i = 0; i < characters_.size(); i++) {
      CharacterState &state = characters_[i];
      const f32 falling = state.velocity.y - 9.81f * time_step;
      state.velocity = {velocities[i].x, falling, velocities[i].z};
    }
    world.move_characters({}, characters_, time_step);
  }

  // Creating and destroying one shape.
  static void churn_sphere()
  {
    sink = Shape::sphere(0.5f).radius();
  }

  static void churn_capsule()
  {
    sink = Shape::capsule(0.5f, 1).radius();
  }

  static void churn_box()
  {
    sink = Shape::box({1, 1, 1}).half_extents().x;
  }

  static void churn_hull(const std::vector<Vec3> &points)
  {
    sink = make_hull(points).volume();
  }

  static void churn_mesh(const Surface &surface)
  {
    sink = f32(make_mesh(surface).triangle_count());
  }

  static void churn_height_field(const Surface &surface)
  {
    sink = f32(make_height_field(surface).triangle_count());
  }

  World world;

private:
  std::vector<CharacterState> characters_;

  static Shape valid(const Result<Shape> &shape)
  {
    if (!shape) {
      std::exit(report_error(shape));
    }
    return *shape;
  }
};

} // namespace benchmarks
