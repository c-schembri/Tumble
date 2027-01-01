#include "geometry/extents.hpp"
#include "world/checks.hpp"
#include "world/inertia.hpp"
#include "world/world_impl.hpp"

namespace tumble {

i32 WorldImpl::create_body(const BodyOptions &body_options, BodyType type)
{
  require_idle();
  const Transform pose{body_options.position, body_options.rotation};
  detail::require(is_finite_pose(pose), "the pose of a body must be finite");
  detail::require(is_finite(body_options.linear_velocity), "a linear velocity must be finite");
  detail::require(is_finite(body_options.angular_velocity), "an angular velocity must be finite");

  const i32 index = allocate_record(bodies, free_bodies);
  BodyRecord &body = bodies[index];
  const u32 generation = body.generation;
  body = {};
  body.generation = generation;
  body.alive = true;
  body.type = type;
  body.center_of_mass = pose.position;
  body.rotation = normalize(pose.rotation);
  body.linear_velocity = body_options.linear_velocity;
  body.angular_velocity = body_options.angular_velocity;
  body.linear_damping = std::max(0.0f, body_options.linear_damping);
  body.angular_damping = std::max(0.0f, body_options.angular_damping);
  body.gravity_scale = body_options.gravity_scale;
  body.locks = body_options.locks;
  body.stop_locked_axes();
  body.can_sleep = body_options.can_sleep;
  body.bullet = body_options.bullet;
  body.user_data = body_options.user_data;
  update_mass(index);
  add_awake(index);

  if (body_options.shape) {
    add_collider(
      index,
      {.shape = *body_options.shape,
        .material = body_options.material,
        .filter = body_options.filter,
        .trigger = body_options.trigger});
  }
  for (const ColliderOptions &collider : body_options.colliders) {
    add_collider(index, collider);
  }
  // Every collider moved the centre of mass, but the options give the velocity of the final one.
  if (type != BodyType::static_body) {
    bodies[index].linear_velocity = body_options.linear_velocity;
    bodies[index].stop_locked_axes();
  }
  return index;
}

void WorldImpl::destroy_body(i32 body)
{
  require_idle();
  wake_neighbours(body);
  for_each_joint_of(body, [&](i32 joint, i32) {
    destroy_joint(joint);
  });
  for_each_collider_of(body, [&](i32 collider) {
    destroy_collider(collider);
  });
  remove_awake(body);
  bodies[body].alive = false;
  bodies[body].generation++;
  free_bodies.push_back(body);
}

void WorldImpl::update_mass(i32 body)
{
  if (bodies[body].has_custom_mass) {
    apply_mass(body, bodies[body].mass_properties);
    return;
  }

  MassProperties total;
  for_each_collider_of(body, [&](i32 index) {
    const ColliderRecord &collider = colliders[index];
    const f32 density = collider.material.density;
    if (!collider.trigger && density > 0) {
      total = combine(total, transformed(collider.shape.mass_properties(density), collider.local_pose));
    }
  });
  if (!(total.mass > 0)) {
    total = {1, {}, Mat3{}};
  }
  apply_mass(body, total);
}

void WorldImpl::apply_mass(i32 index, const MassProperties &properties)
{
  BodyRecord &body = bodies[index];
  const Vec3 position = body.transform().position;
  const Vec3 center = position + rotate(body.rotation, properties.center);
  // The same motion, measured at the new centre.
  body.linear_velocity += cross(body.angular_velocity, center - body.center_of_mass);
  body.stop_locked_axes();
  body.center_of_mass = center;
  body.local_center = properties.center;
  body.mass_properties = properties;

  const f32 inv_mass = body.is_dynamic() && properties.mass > 0 ? 1 / properties.mass : 0;
  body.inv_mass = {
    body.locks.linear_x ? 0 : inv_mass,
    body.locks.linear_y ? 0 : inv_mass,
    body.locks.linear_z ? 0 : inv_mass};
  body.inv_local_inertia = body.is_dynamic() ? inverse(properties.inertia) : Mat3::zero();
  body.gyroscopic = body.is_dynamic() && !body.has_locked_rotation() && !is_nearly_uniform(properties.inertia);

  body.thickness = FLT_MAX;
  body.reach = 0;
  body.has_solid_collider = false;
  for_each_collider_of(index, [&](i32 collider_index) {
    const ColliderRecord &collider = colliders[collider_index];
    body.reach = std::max(body.reach, reach_of(collider.shape, collider.local_pose, properties.center));
    if (!collider.trigger && collider.shape.is_convex()) {
      body.thickness = std::min(body.thickness, collider.thickness);
      body.has_solid_collider = true;
    }
  });
  update_inertia(body);
}

void WorldImpl::update_inertia(BodyRecord &body)
{
  if (!body.is_dynamic()) {
    body.inv_inertia = {};
    return;
  }

  const Mat3 rotation = to_mat3(body.rotation);
  if (!body.has_locked_rotation()) {
    body.inv_inertia = Symmetric3(rotation * body.inv_local_inertia * transpose(rotation));
    return;
  }

  // Invert only the part of the inertia that belongs to the free axes.
  Mat3 inertia = rotation * body.mass_properties.inertia * transpose(rotation);
  const bool is_locked[3] = {body.locks.angular_x, body.locks.angular_y, body.locks.angular_z};
  const f32 scale = std::max(inertia.c0.x, std::max(inertia.c1.y, inertia.c2.z));
  for (i32 axis = 0; axis < 3; axis++) {
    if (!is_locked[axis]) {
      continue;
    }
    for (i32 other = 0; other < 3; other++) {
      inertia[axis][other] = 0;
      inertia[other][axis] = 0;
    }
    inertia[axis][axis] = scale;
  }

  Mat3 inv_inertia = inverse(inertia);
  for (i32 axis = 0; axis < 3; axis++) {
    if (is_locked[axis]) {
      inv_inertia[axis][axis] = 0;
    }
  }
  body.inv_inertia = Symmetric3(inv_inertia);
}

void WorldImpl::set_transform(i32 index, const Transform &pose)
{
  require_idle();
  detail::require(is_finite_pose(pose), "the pose of a body must be finite");
  wake_neighbours(index);

  BodyRecord &body = bodies[index];
  body.rotation = normalize(pose.rotation);
  body.center_of_mass = pose.position + rotate(body.rotation, body.local_center);
  update_inertia(body);
  if (body.enabled) {
    for_each_collider_of(index, [&](i32 collider) {
      replace_in_tree(collider);
    });
  }

  for_each_contact_of(index, [&](i32 contact, i32) {
    contacts[contact].has_poses = false;
  });
  for_each_joint_of(index, [&](i32 joint_index, i32) {
    JointRecord &joint = joints[joint_index];
    if (joint.type != JointType::hinge) {
      return;
    }
    // Keep the number of full turns.
    const f32 previous_angle = joint.angle;
    joint.angle = 0;
    const f32 angle = joint_value(joint);
    joint.angle = angle + 2 * pi * std::round((previous_angle - angle) / (2 * pi));
  });
  wake(index);
}

void WorldImpl::set_enabled(i32 index, bool enabled)
{
  require_idle();
  BodyRecord &body = bodies[index];
  if (body.enabled == enabled) {
    return;
  }

  if (enabled) {
    body.enabled = true;
    for_each_collider_of(index, [&](i32 collider) {
      add_to_tree(collider);
    });
    wake(index);
    return;
  }

  wake_neighbours(index);
  for_each_collider_of(index, [&](i32 collider) {
    destroy_contacts_of(collider);
    remove_from_tree(collider);
  });
  for_each_joint_of(index, [&](i32 joint, i32) {
    remove_joint_from_graph(joint);
  });
  remove_awake(index);
  body.enabled = false;
}

void WorldImpl::set_type(i32 index, BodyType type)
{
  BodyRecord &body = bodies[index];
  if (body.type == type) {
    return;
  }

  // Trees, contacts and colors all depend on the type, so take the body out while it changes.
  const bool was_enabled = body.enabled;
  set_enabled(index, false);
  body.type = type;
  if (type == BodyType::static_body) {
    body.linear_velocity = {};
    body.angular_velocity = {};
  }
  body.force = {};
  body.torque = {};
  update_mass(index);
  if (was_enabled) {
    set_enabled(index, true);
  }
}

void WorldImpl::wake_neighbours(i32 body)
{
  for_each_contact_of(body, [&](i32 contact, i32 other) {
    if (!contacts[contact].sensor && contacts[contact].has_points()) {
      wake(other);
    }
  });
}

void WorldImpl::wake_for_motion(i32 index)
{
  BodyRecord &body = bodies[index];
  const bool is_awake = body.state != 0;
  if (is_awake && body.is_dynamic()) {
    // Whatever touches an awake dynamic body is awake too.
    body.sleep_time = 0;
    return;
  }
  wake(index);
  wake_neighbours(index);
}

} // namespace tumble
