#include "geometry/hull.hpp"
#include "geometry/surface.hpp"
#include "geometry/volume_integrals.hpp"

namespace tumble {
namespace {

// Inertia of a point mass about the origin.
Mat3 point_inertia(Vec3 p, f32 mass)
{
  const f32 total = dot(p, p) * mass;
  return {
    {total - mass * p.x * p.x, -mass * p.x * p.y, -mass * p.x * p.z},
    {-mass * p.y * p.x, total - mass * p.y * p.y, -mass * p.y * p.z},
    {-mass * p.z * p.x, -mass * p.z * p.y, total - mass * p.z * p.z}};
}

MassProperties sphere_mass(f32 radius)
{
  MassProperties result;
  result.mass = 4.0f / 3 * pi * radius * radius * radius;
  result.inertia = Mat3::diagonal(Vec3::splat(0.4f * result.mass * radius * radius));
  return result;
}

MassProperties capsule_mass(f32 radius, f32 half_height)
{
  const f32 r2 = radius * radius;
  const f32 height = 2 * half_height;
  const f32 cylinder = pi * r2 * height;
  const f32 caps = 4.0f / 3 * pi * r2 * radius;
  const f32 about_axis = cylinder * r2 / 2 + caps * 0.4f * r2;
  const f32 across_axis = cylinder * (r2 / 4 + height * height / 12) +
    caps * (0.4f * r2 + height * height / 4 + 0.375f * height * radius);

  MassProperties result;
  result.mass = cylinder + caps;
  result.inertia = Mat3::diagonal({across_axis, about_axis, across_axis});
  return result;
}

MassProperties box_mass(Vec3 half_extents)
{
  const Vec3 squares = mul(half_extents, half_extents);
  MassProperties result;
  result.mass = 8 * half_extents.x * half_extents.y * half_extents.z;
  result.inertia = Mat3::diagonal(
    Vec3{squares.y + squares.z, squares.x + squares.z, squares.x + squares.y} * (result.mass / 3));
  return result;
}

// Half extents of the bounds, with a minimal thickness for flat surfaces.
Vec3 solid_half_extents(const Aabb &box)
{
  const Vec3 half_extents = box.half_extents();
  return max(half_extents, Vec3::splat(1e-3f * length(half_extents)));
}

MassProperties bounds_mass(const Aabb &box)
{
  MassProperties result = box_mass(solid_half_extents(box));
  result.center = box.center();
  return result;
}

// Exact for closed meshes. Open surfaces have no volume and count as their bounding box.
MassProperties mesh_mass(const detail::MeshData &mesh)
{
  const Vec3 origin = mesh.box.center();
  VolumeIntegrals integrals;
  for (i32 i = 0; i < mesh.triangle_count(); i++) {
    Vec3 corners[3];
    mesh.triangle(i, corners);
    const Vec3 a = corners[0] - origin;
    const Vec3 b = corners[1] - origin;
    const Vec3 c = corners[2] - origin;
    integrals.add(dot(a, cross(b, c)), Double3(a + b + c), Double3(a), Double3(b), Double3(c));
  }

  const Vec3 half_extents = solid_half_extents(mesh.box);
  const bool is_closed = integrals.volume > 1e-3 * 8.0 * half_extents.x * half_extents.y * half_extents.z;
  return is_closed ? integrals.mass_properties(origin) : bounds_mass(mesh.box);
}

} // namespace

MassProperties combine(const MassProperties &a, const MassProperties &b)
{
  if (!(a.mass > 0)) {
    return b;
  }
  if (!(b.mass > 0)) {
    return a;
  }

  MassProperties result;
  result.mass = a.mass + b.mass;
  result.center = (a.center * a.mass + b.center * b.mass) / result.mass;
  result.inertia = a.inertia + b.inertia + point_inertia(a.center - result.center, a.mass) +
    point_inertia(b.center - result.center, b.mass);
  return result;
}

MassProperties transformed(const MassProperties &properties, const Transform &pose)
{
  const Mat3 rotation = to_mat3(pose.rotation);
  return {properties.mass, pose * properties.center, rotation * properties.inertia * transpose(rotation)};
}

MassProperties Shape::mass_properties(f32 density) const
{
  MassProperties result;
  switch (type_) {
  case ShapeType::sphere:
    result = sphere_mass(radius_);
    break;
  case ShapeType::capsule:
    result = capsule_mass(radius_, half_.y);
    break;
  case ShapeType::box:
    result = box_mass(half_);
    break;
  case ShapeType::hull:
    result = hull_->unit_mass;
    break;
  case ShapeType::mesh:
    result = mesh_mass(*mesh_);
    break;
  case ShapeType::height_field:
    result = bounds_mass(field_->box);
    break;
  }
  result.mass *= density;
  result.inertia = result.inertia * density;
  return result;
}

f32 Shape::volume() const
{
  return mass_properties(1).mass;
}

} // namespace tumble
