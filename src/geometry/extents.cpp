#include "geometry/extents.hpp"
#include "geometry/gjk.hpp"
#include "geometry/hull.hpp"
#include "geometry/primitives.hpp"

namespace tumble {

f32 thickness_of(const Shape &shape)
{
  switch (shape.type()) {
  case ShapeType::sphere:
  case ShapeType::capsule:
    return shape.radius();
  case ShapeType::box:
    return min_component(shape.half_extents());
  case ShapeType::hull: {
    const HullView hull = shape.hull_data()->view();
    f32 thickness = FLT_MAX;
    for (i32 face = 0; face < hull.face_count; face++) {
      thickness = std::min(thickness, hull.offset(face) - dot(hull.normal(face), hull.center));
    }
    return thickness;
  }
  case ShapeType::mesh:
  case ShapeType::height_field:
    break;
  }
  return 1e6f;
}

f32 reach_of(const Shape &shape, const Transform &pose, Vec3 origin)
{
  f32 reach = 0;
  if (shape.is_convex()) {
    const PointCloud cloud(shape);
    for (i32 i = 0; i < cloud.count(); i++) {
      reach = std::max(reach, length(pose * cloud.point(i) - origin));
    }
    return reach + cloud.radius();
  }

  const Aabb box = shape.bounds();
  for (i32 i = 0; i < 8; i++) {
    const Vec3 corner{i & 1 ? box.lo.x : box.hi.x, i & 2 ? box.lo.y : box.hi.y, i & 4 ? box.lo.z : box.hi.z};
    reach = std::max(reach, length(pose * corner - origin));
  }
  return reach;
}

} // namespace tumble
