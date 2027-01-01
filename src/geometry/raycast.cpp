#include "geometry/hull.hpp"
#include "geometry/primitives.hpp"
#include "geometry/surface_raycast.hpp"
#include <algorithm>

namespace tumble {
namespace {

// All functions here take the ray in the space of the shape.
std::optional<ShapeHit> raycast_sphere(const Ray &ray, Vec3 center, f32 radius)
{
  const Vec3 offset = ray.origin - center;
  const f32 squared_length = dot(ray.direction, ray.direction);
  if (!(squared_length > 0)) {
    return {};
  }

  // Work relative to the closest approach to keep precision for distant origins.
  const f32 closest_t = -dot(offset, ray.direction) / squared_length;
  const Vec3 closest = offset + ray.direction * closest_t;
  const f32 squared_half_chord = radius * radius - dot(closest, closest);
  const bool starts_inside = dot(offset, offset) <= radius * radius;
  if (squared_half_chord < 0 || starts_inside) {
    return {};
  }

  const f32 half_chord_t = std::sqrt(squared_half_chord / squared_length);
  const f32 t = closest_t - half_chord_t;
  if (t < 0 || t > ray.max_fraction) {
    return {};
  }
  const Vec3 normal = (closest - ray.direction * half_chord_t) * (1 / radius);
  return ShapeHit{ray.origin + ray.direction * t, normal, t, -1};
}

std::optional<ShapeHit> raycast_capsule(const Ray &ray, f32 radius, f32 half_height)
{
  const Vec3 o = ray.origin;
  const Vec3 d = ray.direction;
  const f32 from_axis = o.y - std::clamp(o.y, -half_height, half_height);
  const bool starts_inside = o.x * o.x + o.z * o.z + from_axis * from_axis <= radius * radius;
  if (starts_inside) {
    return {};
  }

  // First look at the endless cylinder around the axis.
  const f32 squared_speed = d.x * d.x + d.z * d.z;
  f32 y = o.y;
  if (squared_speed > 1e-12f * dot(d, d)) {
    const f32 inverse = 1 / squared_speed;
    const f32 closest_t = -(o.x * d.x + o.z * d.z) * inverse;
    const f32 closest_x = o.x + d.x * closest_t;
    const f32 closest_z = o.z + d.z * closest_t;
    const f32 squared_half_chord = radius * radius - closest_x * closest_x - closest_z * closest_z;
    if (squared_half_chord < 0) {
      return {};
    }

    const f32 half_chord_t = std::sqrt(squared_half_chord * inverse);
    const f32 t = closest_t - half_chord_t;
    y = o.y + d.y * t;
    if (std::fabs(y) <= half_height) {
      if (t < 0 || t > ray.max_fraction) {
        return {};
      }
      const Vec3 normal = Vec3{closest_x - d.x * half_chord_t, 0, closest_z - d.z * half_chord_t} * (1 / radius);
      return ShapeHit{o + d * t, normal, t, -1};
    }
  }

  // The ray enters the cylinder beyond one end, so only the cap on that side can be hit first.
  return raycast_sphere(ray, {0, y > 0 ? half_height : -half_height, 0}, radius);
}

std::optional<ShapeHit> raycast_box(const Ray &ray, Vec3 half_extents)
{
  f32 enter = -1;
  f32 exit = ray.max_fraction;
  i32 enter_axis = -1;
  for (i32 axis = 0; axis < 3; axis++) {
    const f32 origin = ray.origin[axis];
    const f32 half = half_extents[axis];
    if (ray.direction[axis] == 0) {
      if (std::fabs(origin) > half) {
        return {};
      }
      continue;
    }

    const f32 inverse = 1 / ray.direction[axis];
    const f32 a = (-half - origin) * inverse;
    const f32 b = (half - origin) * inverse;
    if (std::min(a, b) > enter) {
      enter = std::min(a, b);
      enter_axis = axis;
    }
    exit = std::min(exit, std::max(a, b));
  }
  if (enter_axis < 0 || enter < 0 || enter > exit) {
    return {};
  }

  Vec3 normal{};
  normal[enter_axis] = ray.direction[enter_axis] > 0 ? -1.0f : 1.0f;
  return ShapeHit{ray.origin + ray.direction * enter, normal, enter, -1};
}

std::optional<ShapeHit> raycast_hull(const Ray &ray, const HullView &hull)
{
  f32 enter = -1;
  f32 exit = ray.max_fraction;
  i32 enter_face = -1;
  for (i32 face = 0; face < hull.face_count; face++) {
    const Vec3 normal = hull.normal(face);
    const f32 depth = hull.offset(face) - dot(normal, ray.origin);
    const f32 speed = dot(normal, ray.direction);
    if (speed == 0) {
      if (depth < 0) {
        return {};
      }
      continue;
    }

    const f32 t = depth / speed;
    if (speed > 0) {
      exit = std::min(exit, t);
    } else if (t > enter) {
      enter = t;
      enter_face = face;
    }
    if (enter > exit) {
      return {};
    }
  }
  if (enter_face < 0 || enter < 0) {
    return {};
  }
  return ShapeHit{ray.origin + ray.direction * enter, hull.normal(enter_face), enter, -1};
}

} // namespace

std::optional<ShapeHit> Shape::raycast(const Ray &ray, const Transform &pose) const
{
  const Ray local{inverse_transform(pose, ray.origin), inverse_rotate(pose.rotation, ray.direction), ray.max_fraction};
  std::optional<ShapeHit> hit;
  switch (type_) {
  case ShapeType::sphere:
    hit = raycast_sphere(local, {}, radius_);
    break;
  case ShapeType::capsule:
    hit = raycast_capsule(local, radius_, half_.y);
    break;
  case ShapeType::box:
    hit = raycast_box(local, half_);
    break;
  case ShapeType::hull:
    hit = raycast_hull(local, hull_->view());
    break;
  case ShapeType::mesh:
    hit = raycast_mesh(local, *mesh_);
    break;
  case ShapeType::height_field:
    hit = raycast_height_field(local, *field_);
    break;
  }

  if (hit) {
    hit->point = ray.origin + ray.direction * hit->fraction;
    hit->normal = rotate(pose.rotation, hit->normal);
  }
  return hit;
}

} // namespace tumble
