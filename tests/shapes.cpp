#include "geometry/hull.hpp"
#include "geometry/surface.hpp"
#include "support.hpp"
#include <limits>

using namespace support;

// Checks Euler's formula and that no input point sticks out.
static void check_hull(const Shape &shape, const Array<Vec3> &input, f32 tolerance)
{
  const tumble::detail::HullData &data = *shape.hull_data();
  const HullView hull = data.view();
  CHECK(hull.vertex_count - hull.edge_count + hull.face_count == 2);

  f32 farthest = 0;
  for (const Vec3 &point : input) {
    for (i32 face = 0; face < hull.face_count; face++) {
      farthest = std::max(farthest, dot(hull.normal(face), point) - hull.offset(face));
    }
  }
  CHECK(farthest <= tolerance);
}

TEST_CASE("The hull of a lattice in a box has the faces of the box")
{
  Array<Vec3> points;
  for (i32 x = 0; x <= 6; x++) {
    for (i32 y = 0; y <= 6; y++) {
      for (i32 z = 0; z <= 6; z++) {
        points.push_back({f32(x) / 3 - 1, f32(y) / 3 - 1, f32(z) / 3 - 1});
      }
    }
  }

  const Shape shape = valid(Shape::hull(points));
  CHECK(shape.hull_data()->vertex_count == 8);
  CHECK(shape.hull_data()->face_count == 6);
  CHECK(shape.hull_data()->edge_count == 12);
  check_hull(shape, points, 1e-4f);
}

TEST_CASE("Hulls contain all points of random clouds")
{
  Random random;
  for (i32 round = 0; round < 200; round++) {
    const Vec3 scale{random.between(0.01f, 10), random.between(0.01f, 10), random.between(0.01f, 10)};
    const std::size_t count = 5 + random.index(60);
    const bool on_sphere = round % 2 != 0;
    Array<Vec3> points;
    for (std::size_t i = 0; i < count; i++) {
      const Vec3 point = on_sphere ? random.direction()
                                   : Vec3{random.between(-1, 1), random.between(-1, 1), random.between(-1, 1)};
      points.push_back(mul(point, scale));
    }
    check_hull(valid(Shape::hull(points)), points, 1e-3f * length(scale));
  }
}

TEST_CASE("The hull of a dense cloud is simplified but keeps its volume")
{
  Random random;
  Array<Vec3> points;
  for (i32 i = 0; i < 5000; i++) {
    points.push_back(random.direction());
  }

  const Shape shape = valid(Shape::hull(points));
  const f32 sphere_volume = 4.18879f;
  CHECK(shape.vertex_count() <= Shape::max_hull_vertices);
  CHECK(shape.volume() > 0.9f * sphere_volume);
}

TEST_CASE("Cylinders and cones merge coplanar triangles into single faces")
{
  const Shape cylinder = Shape::cylinder(1, 2, 16);
  CHECK(cylinder.hull_data()->face_count == 18);
  CHECK(cylinder.hull_data()->vertex_count == 32);

  const Shape cone = Shape::cone(1, 1, 12);
  CHECK(cone.hull_data()->face_count == 13);
}

TEST_CASE("Hulls report points that enclose no volume")
{
  const Vec3 flat[] = {{0, 0, 0}, {1, 0, 0}, {0, 0, 1}, {1, 0, 1}, {0.5f, 0, 0.5f}};
  const auto flat_hull = Shape::hull(flat);
  REQUIRE_FALSE(flat_hull);
  CHECK(flat_hull.error() == ShapeError::flat_points);

  const auto empty_hull = Shape::hull({});
  REQUIRE_FALSE(empty_hull);
  CHECK(empty_hull.error() == ShapeError::flat_points);

  Array<Vec3> broken = box_corners({1, 1, 1});
  broken[3].y = std::numeric_limits<f32>::quiet_NaN();
  const auto broken_hull = Shape::hull(broken);
  REQUIRE_FALSE(broken_hull);
  CHECK(broken_hull.error() == ShapeError::not_finite);
}

TEST_CASE("Meshes report unusable triangles")
{
  const Vec3 vertices[] = {{0, 0, 0}, {0, 0, 1}, {1, 0, 0}};

  const u32 incomplete[] = {0, 1};
  const auto incomplete_mesh = Shape::mesh(vertices, incomplete);
  REQUIRE_FALSE(incomplete_mesh);
  CHECK(incomplete_mesh.error() == ShapeError::incomplete_triangle);

  const u32 out_of_range[] = {0, 1, 3};
  const auto out_of_range_mesh = Shape::mesh(vertices, out_of_range);
  REQUIRE_FALSE(out_of_range_mesh);
  CHECK(out_of_range_mesh.error() == ShapeError::index_out_of_range);

  const u32 without_area[] = {0, 1, 1};
  const auto empty_mesh = Shape::mesh(vertices, without_area);
  REQUIRE_FALSE(empty_mesh);
  CHECK(empty_mesh.error() == ShapeError::no_triangles);
}

TEST_CASE("Height fields report unusable samples")
{
  const f32 heights[] = {0, 0, 0, 0};

  const auto single_row = Shape::height_field({.columns = 4, .rows = 1, .heights = heights});
  REQUIRE_FALSE(single_row);
  CHECK(single_row.error() == ShapeError::too_few_samples);

  const auto wrong_count = Shape::height_field({.columns = 3, .rows = 2, .heights = heights});
  REQUIRE_FALSE(wrong_count);
  CHECK(wrong_count.error() == ShapeError::wrong_sample_count);

  const auto without_width = Shape::height_field({.columns = 2, .rows = 2, .heights = heights, .scale = {0, 1, 1}});
  REQUIRE_FALSE(without_width);
  CHECK(without_width.error() == ShapeError::bad_scale);

  const auto field = valid(Shape::height_field({.columns = 2, .rows = 2, .heights = heights}));
  const auto mirrored = field.scaled({-1, 1, 1});
  REQUIRE_FALSE(mirrored);
  CHECK(mirrored.error() == ShapeError::mirrored_height_field);
}

TEST_CASE("Shape errors explain themselves")
{
  const Error error = make_error_code(ShapeError::flat_points);
  CHECK(std::string_view(error.category().name()) == "tumble.shape");
  CHECK_FALSE(error.message().empty());
}

TEST_CASE("Scaled hulls and mirrored shapes keep their sides outward")
{
  const Shape wide = valid(box_hull({1, 1, 1}).scaled({5, 1, 1}));
  const auto hit = wide.raycast(Ray::between({3, 10, 0}, {3, -10, 0}));
  REQUIRE(hit);
  if (hit) {
    CHECK(hit->point.y == near(1, 1e-4));
    CHECK(hit->normal.y == near(1, 1e-5));
  }
  CHECK(wide.contains({4.9f, 0, 0}));
  CHECK_FALSE(wide.contains({5.1f, 0, 0}));

  const Shape mirrored_hull = valid(box_hull({1, 2, 3}).scaled({-1, 1, 1}));
  CHECK(mirrored_hull.volume() == near(48, 1e-2));

  const Shape ring = torus(24, 12, 2, 0.5f);
  const Shape mirrored_ring = valid(ring.scaled({-1, 2, 1}));
  CHECK(mirrored_ring.volume() == near(2 * ring.volume(), 1e-2 * ring.volume()));
}

TEST_CASE("Spheres can only be scaled evenly")
{
  const auto uneven = Shape::sphere(1).scaled({1, 2, 1});
  REQUIRE_FALSE(uneven);
  CHECK(uneven.error() == ShapeError::uneven_scale);

  const Shape doubled = valid(Shape::sphere(1).scaled({2, -2, 2}));
  CHECK(doubled.radius() == 2);
}

TEST_CASE("Edges inside a flat part of a mesh are inactive")
{
  const Vec3 vertices[] = {{0, 0, 0}, {0, 0, 1}, {1, 0, 0}, {1, 0, 1}, {2, -1, 0}, {2, -1, 1}};
  const u32 indices[] = {0, 1, 2, 2, 1, 3, 2, 3, 4, 4, 3, 5};
  const Shape mesh = valid(Shape::mesh(vertices, indices));

  i32 active_count = 0;
  for (const EdgeFlags flags : mesh.mesh_data()->active_edges) {
    active_count += std::popcount(flags);
  }
  // Six open edges plus the convex fold, seen from both sides.
  CHECK(active_count == 8);
}
