#include "support.hpp"
#include <cfloat>

using namespace support;

// Where a ray first hits the front of any triangle, FLT_MAX when it misses.
static f32 slow_raycast(const Shape &mesh, const Ray &ray)
{
  f32 nearest = FLT_MAX;
  for (i32 triangle = 0; triangle < mesh.triangle_count(); triangle++) {
    Vec3 corners[3];
    mesh.triangle(triangle, corners);
    const Vec3 normal = cross(corners[1] - corners[0], corners[2] - corners[0]);
    const f32 speed = dot(normal, ray.direction);
    if (speed >= 0) {
      continue;
    }

    const f32 fraction = dot(normal, corners[0] - ray.origin) / speed;
    const Vec3 point = ray.origin + ray.direction * fraction;
    bool is_hit = fraction >= 0 && fraction <= ray.max_fraction;
    for (i32 i = 0; i < 3; i++) {
      const Vec3 edge = corners[(i + 1) % 3] - corners[i];
      is_hit = is_hit && dot(cross(edge, point - corners[i]), normal) >= 0;
    }
    if (is_hit) {
      nearest = std::min(nearest, fraction);
    }
  }
  return nearest;
}

TEST_CASE("Ray casts against a mesh find the same hit as testing every triangle")
{
  const Shape ring = torus(48, 24, 2, 0.5f);
  Random random;
  i32 hit_count = 0;
  i32 wrong_count = 0;
  for (i32 i = 0; i < 5000; i++) {
    const Vec3 origin = random.direction() * 5;
    const Vec3 direction = random.direction();
    const Vec3 target = direction * random.between(0, 2.5f);
    const Ray ray{origin, target - origin, 2};
    const auto hit = ring.raycast(ray);
    const f32 expected = slow_raycast(ring, ray);
    hit_count += hit.has_value();
    wrong_count += hit.has_value() != (expected < FLT_MAX);
    wrong_count += hit && std::fabs(hit->fraction - expected) > 1e-4f;
  }
  CHECK(hit_count > 1000);
  CHECK(wrong_count <= 2);
}

TEST_CASE("Ray casts against convex shapes stop at their surface")
{
  const Shape shapes[] =
    {Shape::sphere(0.4f), Shape::capsule(0.3f, 0.7f), Shape::box({0.3f, 0.9f, 0.5f}), Shape::cylinder(0.5f, 0.6f, 12)};
  const Shape probe = Shape::sphere(1e-3f);
  const Vec3 center{1, 1, 1};
  Random random;
  i32 hit_count = 0;
  i32 wrong_count = 0;
  for (i32 i = 0; i < 20000; i++) {
    const Shape &shape = shapes[i % 4];
    const Transform pose{center, random.rotation()};
    const Vec3 origin = center + random.direction() * 3;
    const Vec3 direction = random.direction();
    const Vec3 target = center + direction * random.between(0, 1.2f);
    const Ray ray{origin, target - origin, 3};
    const auto point_at = [&](f32 fraction) {
      return ray.origin + ray.direction * fraction;
    };
    const auto hit = shape.raycast(ray, pose);
    if (hit) {
      hit_count++;
      wrong_count += distance(shape, pose, probe, {hit->point, {}}).distance > 1e-3f;
      wrong_count += dot(hit->normal, ray.direction) > 1e-4f;
      wrong_count += shape.contains(point_at(hit->fraction * 0.999f), pose);
    } else {
      for (i32 k = 0; k <= 30; k++) {
        wrong_count += shape.contains(point_at(f32(k) * 0.1f), pose);
      }
    }
  }
  CHECK(hit_count > 5000);
  CHECK(wrong_count <= 5);
}

static Shape wavy_field()
{
  constexpr i32 samples = 33;
  Array<f32> heights;
  for (i32 row = 0; row < samples; row++) {
    for (i32 column = 0; column < samples; column++) {
      heights.push_back(std::sin(f32(column) * 0.4f) * std::cos(f32(row) * 0.3f));
    }
  }
  return valid(Shape::height_field({.columns = samples, .rows = samples, .heights = heights, .scale = {0.5f, 2, 1}}));
}

static Shape mesh_of(const Shape &surface)
{
  Array<Vec3> vertices;
  Array<u32> indices;
  for (i32 triangle = 0; triangle < surface.triangle_count(); triangle++) {
    Vec3 corners[3];
    surface.triangle(triangle, corners);
    for (const Vec3 &corner : corners) {
      indices.push_back(u32(vertices.size()));
      vertices.push_back(corner);
    }
  }
  return valid(Shape::mesh(vertices, indices));
}

TEST_CASE("Ray casts against a height field agree with a mesh of the same surface")
{
  const Shape field = wavy_field();
  CHECK(field.triangle_count() == 32 * 32 * 2);

  const Shape mesh = mesh_of(field);
  Random random;
  i32 hit_count = 0;
  i32 wrong_count = 0;
  for (i32 i = 0; i < 5000; i++) {
    const Vec3 origin{random.between(-12, 12), random.between(2.5f, 9), random.between(-20, 20)};
    const Vec3 target{random.between(-8, 8), random.between(-2, 2), random.between(-16, 16)};
    const Ray ray{origin, target - origin, 1.5f};
    const auto field_hit = field.raycast(ray);
    const auto mesh_hit = mesh.raycast(ray);
    hit_count += field_hit.has_value();
    if (field_hit.has_value() != mesh_hit.has_value()) {
      wrong_count++;
    } else if (field_hit) {
      const bool same_place = std::fabs(field_hit->fraction - mesh_hit->fraction) <= 1e-4f;
      const bool same_normal = dot(field_hit->normal, mesh_hit->normal) >= 0.999f;
      wrong_count += !same_place || !same_normal;
    }
  }
  CHECK(hit_count > 2000);
  CHECK(wrong_count <= 3);
}

TEST_CASE("Rays don't slip through the grid lines of a height field")
{
  constexpr i32 side = 33;
  Array<f32> heights;
  for (i32 i = 0; i < side * side; i++) {
    heights.push_back(std::sin(f32(i % side) * 0.7f) + std::cos(f32(i / side) * 0.9f));
  }
  Random random;
  for (const f32 cell : {1.0f, 0.37f}) {
    const Shape field = valid(
      Shape::height_field({.columns = side, .rows = side, .heights = heights, .scale = {cell, 1, cell}}));
    const auto beside_grid_line = [&] {
      const f32 line = (f32(random.index(side - 4)) - f32(side / 2 - 2)) * cell;
      const i32 steps = i32(random.index(7)) - 3;
      f32 position = line;
      for (i32 i = 0; i < std::abs(steps); i++) {
        position = std::nextafter(position, steps < 0 ? -FLT_MAX : FLT_MAX);
      }
      return position;
    };
    i32 misses = 0;
    for (i32 i = 0; i < 20000; i++) {
      const f32 across = random.between(-10, 10) * cell;
      const f32 along = beside_grid_line();
      // Every other ray leans by next to nothing.
      const f32 lean = i % 2 == 0 ? 0 : random.between(-1e-5f, 1e-5f);
      const bool is_column = i % 4 < 2;
      const Vec3 origin = is_column ? Vec3{along, 10, across} : Vec3{across, 10, along};
      const Vec3 direction = is_column ? Vec3{lean, -20, 0} : Vec3{0, -20, lean};
      misses += field.raycast({origin, direction}) ? 0 : 1;
    }
    CHECK(misses == 0);
  }
}
