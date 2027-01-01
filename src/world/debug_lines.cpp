#include "geometry/hull.hpp"
#include "geometry/primitives.hpp"
#include "geometry/surface.hpp"
#include "world/world_impl.hpp"

namespace tumble {
namespace {

// Draws in the space of a transform.
class LinePainter {
public:
  LinePainter(Array<DebugLine> &lines, const Transform &space, u32 color) : lines_(lines), space_(space), color_(color)
  {
  }

  void line(Vec3 a, Vec3 b)
  {
    lines_.push_back({space_ * a, space_ * b, color_});
  }

  // An arc of `angle` radians that begins at center + x and runs towards y.
  void arc(Vec3 center, Vec3 x, Vec3 y, f32 angle, i32 segments)
  {
    Vec3 previous = center + x;
    for (i32 i = 1; i <= segments; i++) {
      const f32 a = angle * f32(i) / f32(segments);
      const Vec3 next = center + x * std::cos(a) + y * std::sin(a);
      line(previous, next);
      previous = next;
    }
  }

  void box(const Aabb &box)
  {
    // Bits 0 to 2 of an index tell on which side of x, y and z a corner lies.
    Vec3 corners[8];
    for (i32 i = 0; i < 8; i++) {
      const Vec3 corner{i & 1 ? box.hi.x : box.lo.x, i & 2 ? box.hi.y : box.lo.y, i & 4 ? box.hi.z : box.lo.z};
      corners[i] = space_ * corner;
    }
    for (i32 i = 0; i < 8; i++) {
      for (const i32 axis_bit : {1, 2, 4}) {
        if ((i & axis_bit) == 0) {
          lines_.push_back({corners[i], corners[i | axis_bit], color_});
        }
      }
    }
  }

  void sphere(f32 radius)
  {
    for (i32 axis = 0; axis < 3; axis++) {
      Vec3 x{};
      Vec3 y{};
      x[axis] = radius;
      y[(axis + 1) % 3] = radius;
      arc({}, x, y, 2 * pi, 24);
    }
  }

  void capsule(f32 radius, f32 half_height)
  {
    for (const f32 side : {-1.0f, 1.0f}) {
      const Vec3 center{0, side * half_height, 0};
      const Vec3 outward{0, side * radius, 0};
      arc(center, {radius, 0, 0}, {0, 0, radius}, 2 * pi, 24);
      arc(center, {radius, 0, 0}, outward, pi, 12);
      arc(center, {0, 0, radius}, outward, pi, 12);
      line({side * radius, -half_height, 0}, {side * radius, half_height, 0});
      line({0, -half_height, side * radius}, {0, half_height, side * radius});
    }
  }

  void hull(const HullView &hull)
  {
    for (i32 edge = 0; edge < hull.edge_count; edge++) {
      line(hull.vertex(hull.edge_vertices[edge][0]), hull.vertex(hull.edge_vertices[edge][1]));
    }
  }

  void triangle(const Vec3 corners[3])
  {
    line(corners[0], corners[1]);
    line(corners[1], corners[2]);
    line(corners[2], corners[0]);
  }

  void triangles(const Shape &surface)
  {
    for (i32 i = 0; i < surface.triangle_count(); i++) {
      Vec3 corners[3];
      surface.triangle(i, corners);
      triangle(corners);
    }
  }

  // Only the triangles whose bounds touch `region`, which is in world space and must be finite.
  void triangles_in(const Shape &surface, const Aabb &region)
  {
    const Transform to_surface{inverse_transform(space_, {}), conjugate(space_.rotation)};
    const Aabb local_region = transform_box(to_surface, region);
    // Rounding must not lose a triangle here. The exact test follows in world space.
    const Aabb search_box = local_region.expanded(
      1e-5f * (length(to_surface.position) + length(region.hi - region.lo)));
    for_each_triangle(surface, search_box, [&](i32, const Vec3 corners[3], EdgeFlags) {
      const Vec3 world_corners[3] = {space_ * corners[0], space_ * corners[1], space_ * corners[2]};
      if (triangle_bounds(world_corners).overlaps(region)) {
        triangle(corners);
      }
      return true;
    });
  }

  void shape(const Shape &shape)
  {
    switch (shape.type()) {
    case ShapeType::sphere:
      sphere(shape.radius());
      break;
    case ShapeType::capsule:
      capsule(shape.radius(), shape.half_height());
      break;
    case ShapeType::box:
      box({-shape.half_extents(), shape.half_extents()});
      break;
    case ShapeType::hull:
      hull(shape.hull_data()->view());
      break;
    case ShapeType::mesh:
    case ShapeType::height_field:
      triangles(shape);
      break;
    }
  }

private:
  Array<DebugLine> &lines_;
  Transform space_;
  u32 color_;
};

constexpr u32 trigger_color = 0xE0C040;
constexpr u32 static_color = 0x80A080;
constexpr u32 kinematic_color = 0x8080E0;
constexpr u32 awake_color = 0xE09060;
constexpr u32 asleep_color = 0x909090;
constexpr u32 bounds_color = 0x406080;
constexpr u32 contact_color = 0xFF3030;
constexpr u32 joint_arm_color = 0x40C0C0;
constexpr u32 joint_gap_color = 0xFF00FF;

u32 color_of(const ColliderRecord &collider, const BodyRecord &body)
{
  if (collider.trigger) {
    return trigger_color;
  }
  switch (body.type) {
  case BodyType::static_body:
    return static_color;
  case BodyType::kinematic_body:
    return kinematic_color;
  case BodyType::dynamic_body:
    break;
  }
  return body.state ? awake_color : asleep_color;
}

// The colliders to draw, in the order of their indices.
Array<i32> selected_colliders(const WorldImpl &world, const DebugOptions &options)
{
  Array<i32> selected;
  const auto add = [&](i32 index) {
    const ColliderRecord &collider = world.colliders[index];
    const bool is_in_region = !options.region || collider.bounds.overlaps(*options.region);
    if (is_in_region && (collider.filter.category & options.mask) != 0) {
      selected.push_back(index);
    }
    return true;
  };

  if (options.region) {
    world.query_trees(*options.region, add);
    std::sort(selected.begin(), selected.end());
    return selected;
  }
  for (std::size_t i = 0; i < world.colliders.size(); i++) {
    const bool is_in_tree = world.colliders[i].alive && world.colliders[i].leaf >= 0;
    if (is_in_tree) {
      add(i32(i));
    }
  }
  return selected;
}

} // namespace

Array<DebugLine> World::debug_lines(const DebugOptions &options) const
{
  const auto is_in_region = [&](const Aabb &box) {
    return !options.region || options.region->overlaps(box);
  };

  Array<DebugLine> lines;
  if (options.shapes || options.bounds) {
    for (const i32 index : selected_colliders(*impl_, options)) {
      const ColliderRecord &collider = impl_->colliders[index];
      if (options.bounds) {
        LinePainter(lines, {}, bounds_color).box(collider.bounds);
      }
      if (options.shapes) {
        LinePainter painter(lines, collider.world_pose, color_of(collider, impl_->bodies[collider.body]));
        if (options.region && !collider.shape.is_convex()) {
          // The region may be endless, the bounds are not.
          const Aabb &bounds = collider.bounds;
          painter.triangles_in(
            collider.shape,
            {max(options.region->lo, bounds.lo), min(options.region->hi, bounds.hi)});
        } else {
          painter.shape(collider.shape);
        }
      }
    }
  }

  if (options.contacts) {
    for_each_contact([&](const ContactInfo &contact) {
      const u32 categories = contact.a.filter().category | contact.b.filter().category;
      if ((categories & options.mask) == 0) {
        return;
      }
      for (const ContactManifold &manifold : contact.manifolds) {
        for (i32 i = 0; i < manifold.point_count; i++) {
          const Vec3 start = manifold.points[i].position;
          if (!is_in_region({start, start})) {
            continue;
          }
          lines.push_back({start, start + manifold.normal * 0.2f, contact_color});
        }
      }
    });
  }

  if (options.joints) {
    for (const JointRecord &joint : impl_->joints) {
      if (!joint.alive) {
        continue;
      }

      const WorldImpl::JointFrames frames = impl_->frames_of(joint);
      const Vec3 center_a = impl_->bodies[joint.body_a].center_of_mass;
      const Vec3 center_b = joint.body_b >= 0 ? impl_->bodies[joint.body_b].center_of_mass : frames.b.position;
      Aabb box;
      for (const Vec3 point : {center_a, frames.a.position, frames.b.position, center_b}) {
        box.add(point);
      }
      if (!is_in_region(box)) {
        continue;
      }

      lines.push_back({center_a, frames.a.position, joint_arm_color});
      lines.push_back({frames.a.position, frames.b.position, joint_gap_color});
      if (joint.body_b >= 0) {
        lines.push_back({frames.b.position, center_b, joint_arm_color});
      }
    }
  }

  if (options.centers_of_mass) {
    for (const BodyRecord &body : impl_->bodies) {
      const bool is_drawn = body.alive && body.is_dynamic() && is_in_region({body.center_of_mass, body.center_of_mass});
      if (!is_drawn) {
        continue;
      }
      // Red, green and blue for x, y and z.
      const Transform pose{body.center_of_mass, body.rotation};
      LinePainter(lines, pose, 0xFF0000).line({}, {0.1f, 0, 0});
      LinePainter(lines, pose, 0x00FF00).line({}, {0, 0.1f, 0});
      LinePainter(lines, pose, 0x0000FF).line({}, {0, 0, 0.1f});
    }
  }
  return lines;
}

} // namespace tumble
