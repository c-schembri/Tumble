#include "support.hpp"

using namespace support;

static f32 depth_of(const ContactManifold &manifold)
{
  f32 depth = 0;
  for (i32 i = 0; i < manifold.point_count; i++) {
    depth = std::max(depth, -manifold.points[i].separation);
  }
  return depth;
}

// What moving a shape out of another one by the reported depth showed.
struct SeparationCounts {
  i32 contacts = 0;
  i32 still_overlapping = 0;
  i32 too_deep = 0;
  i32 missed = 0;
};

static void check_separation(
  const Shape &a,
  const Transform &pose_a,
  const Shape &b,
  const Transform &pose_b,
  SeparationCounts &counts)
{
  const auto overlaps_after_moving = [&](Vec3 movement) {
    return overlaps(a, pose_a, b, {pose_b.position + movement, pose_b.rotation});
  };
  const auto manifolds = collide(a, pose_a, b, pose_b);
  if (manifolds.empty()) {
    // Only grazing contacts may be missed.
    const Vec3 outward = normalize(pose_b.position - pose_a.position);
    counts.missed += overlaps_after_moving({}) && overlaps_after_moving(outward * 2e-3f);
    return;
  }

  counts.contacts++;
  counts.missed += distance(a, pose_a, b, pose_b).distance > 1e-4f;
  const ContactManifold &manifold = manifolds[0];
  CHECK(length(manifold.normal) == near(1, 1e-4));

  // The chosen axis may be a face that is slightly worse than an edge, but never by much.
  const f32 depth = depth_of(manifold);
  counts.still_overlapping += overlaps_after_moving(manifold.normal * (depth * 1.01f + 2e-3f));
  if (depth > 0.01f) {
    counts.too_deep += !overlaps_after_moving(manifold.normal * (depth * 0.9f - 2e-3f));
  }
}

TEST_CASE("Moving a shape by the contact depth along the normal just separates it")
{
  constexpr i32 shape_count = 5;
  const Shape shapes[shape_count] = {
    Shape::sphere(0.4f),
    Shape::capsule(0.3f, 0.7f),
    Shape::box({0.3f, 0.9f, 0.5f}),
    Shape::cylinder(0.5f, 0.6f, 12),
    box_hull({0.5f, 0.5f, 0.5f})};
  SeparationCounts counts[shape_count][shape_count];
  Random random;
  for (i32 i = 0; i < 50000; i++) {
    const i32 a = i % shape_count;
    const i32 b = i / shape_count % shape_count;
    const Vec3 center{1, 2, 3};
    const Transform pose_a{center, random.rotation()};
    const Vec3 direction = random.direction();
    const Transform pose_b{center + direction * random.between(0.3f, 1.6f), random.rotation()};
    check_separation(shapes[a], pose_a, shapes[b], pose_b, counts[a][b]);
  }

  for (i32 a = 0; a < shape_count; a++) {
    for (i32 b = 0; b < shape_count; b++) {
      CAPTURE(a);
      CAPTURE(b);
      const SeparationCounts &pair = counts[a][b];
      CAPTURE(pair.still_overlapping);
      CAPTURE(pair.too_deep);
      CAPTURE(pair.missed);
      CHECK(pair.still_overlapping + pair.too_deep + pair.missed <= pair.contacts / 200);
    }
  }
}

TEST_CASE("Boxes and equal hulls produce the same contacts")
{
  const Vec3 half_extents_a{0.5f, 0.8f, 0.3f};
  const Vec3 half_extents_b{0.6f, 0.4f, 0.7f};
  const Shape box_a = Shape::box(half_extents_a);
  const Shape box_b = Shape::box(half_extents_b);
  const Shape hull_a = box_hull(half_extents_a);
  const Shape hull_b = box_hull(half_extents_b);
  Random random;
  i32 contact_count = 0;
  i32 different_count = 0;
  for (i32 i = 0; i < 20000; i++) {
    const Transform pose_a{{}, random.rotation()};
    const Vec3 direction = random.direction();
    const Transform pose_b{direction * random.between(0.4f, 1.5f), random.rotation()};
    const auto boxes = collide(box_a, pose_a, box_b, pose_b);
    const auto hulls = collide(hull_a, pose_a, hull_b, pose_b);
    if (boxes.empty() != hulls.empty()) {
      different_count++;
      continue;
    }
    if (boxes.empty()) {
      continue;
    }

    contact_count++;
    const bool same_depth = std::fabs(depth_of(boxes[0]) - depth_of(hulls[0])) <= 1e-3f;
    const bool same_normal = dot(boxes[0].normal, hulls[0].normal) >= 0.999f;
    different_count += !same_depth || !same_normal;
  }
  CHECK(contact_count > 5000);
  CHECK(different_count < contact_count / 200);
}

TEST_CASE("Resting shapes are supported over their whole base")
{
  const Shape ground = Shape::box({10, 1, 10});
  const Transform ground_pose{{0, -1, 0}, {}};
  const auto count_points = [&](const Shape &shape, const Transform &pose) {
    const auto manifolds = collide(ground, ground_pose, shape, pose, 0.01f);
    return manifolds.empty() ? 0 : manifolds[0].point_count;
  };
  const Transform turned_pose{{0, 0.499f, 0}, Quat::axis_angle({0, 1, 0}, 0.3f)};
  CHECK(count_points(Shape::box({0.5f, 0.5f, 0.5f}), turned_pose) == 4);
  CHECK(count_points(Shape::cylinder(0.5f, 0.5f), {{0, 0.499f, 0}, {}}) == 4);
}

TEST_CASE("Both ends of a slightly tilted capsule touch with their own depth")
{
  // 4 m long and tilted by 2 mm.
  const Transform pose{{0, 0.495f, 0}, Quat::axis_angle({0, 0, 1}, pi / 2 + 0.0005f)};
  const auto manifolds = collide(Shape::box({10, 1, 10}), {{0, -1, 0}, {}}, Shape::capsule(0.5f, 2), pose);
  REQUIRE(manifolds.size() == 1);
  if (manifolds.size() != 1) {
    return;
  }

  const ContactManifold &manifold = manifolds[0];
  CHECK(manifold.point_count == 2);
  const f32 difference = std::fabs(manifold.points[0].separation - manifold.points[1].separation);
  CHECK(difference == near(0.002, 2e-4));
}

TEST_CASE("A triangle that cuts through the middle of a capsule still pushes it somewhere")
{
  const Shape mesh = grid_mesh(8, 4, [](f32 x, f32 z) { return 0.6f * std::sin(3 * x) * std::cos(2 * z); });
  Random random;
  i32 contacts = 0;
  i32 without_direction = 0;
  for (i32 i = 0; i < 4000; i++) {
    const Vec3 position{random.between(-1.5f, 1.5f), random.between(-1.0f, 1.0f), random.between(-1.5f, 1.5f)};
    const auto manifolds = collide(mesh, {}, Shape::capsule(0.3f, 1.2f), {position, random.rotation()});
    for (const ContactManifold &manifold : manifolds) {
      contacts++;
      without_direction += !is_finite(manifold.normal) || std::fabs(length(manifold.normal) - 1) > 1e-3f;
      for (i32 k = 0; k < manifold.point_count; k++) {
        without_direction += !is_finite(manifold.points[k].position) || !std::isfinite(manifold.points[k].separation);
      }
    }
  }
  CHECK(contacts > 2000);
  CHECK(without_direction == 0);
}
