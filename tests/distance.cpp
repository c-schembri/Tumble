#include "support.hpp"

using namespace support;

TEST_CASE("The distance from a sphere to a box is right at every scale")
{
  Random random;
  for (const f32 size : {0.0005f, 0.008f, 0.1f, 1.0f, 100.0f}) {
    const Vec3 half_extents = Vec3::splat(size);
    const Shape box = box_hull(half_extents);
    const Shape ball = Shape::sphere(0.5f * size);
    i32 wrong_count = 0;
    for (i32 i = 0; i < 2000; i++) {
      const Vec3 direction = random.direction();
      const Vec3 center = direction * (size * random.between(1.2f, 2.3f));
      const Vec3 nearest = max(-half_extents, min(half_extents, center));
      const f32 expected = distance(center, nearest) - 0.5f * size;
      const bool is_grazing = std::fabs(expected) < 1e-3f * size;
      if (is_grazing) {
        continue;
      }

      const Transform pose{center, {}};
      const DistanceResult result = distance(box, {}, ball, pose);
      wrong_count += std::fabs(result.distance - std::max(expected, 0.0f)) > 1e-3f * size;
      wrong_count += overlaps(box, {}, ball, pose) != (expected < 0);
    }
    CHECK(wrong_count == 0);
  }
}

TEST_CASE("Distances are symmetric and their normals separate the shapes")
{
  Random random;
  const Shape shapes[] = {
    Shape::sphere(0.4f),
    Shape::capsule(0.3f, 0.7f),
    Shape::box({0.3f, 0.9f, 0.5f}),
    Shape::cylinder(0.5f, 0.6f, 12),
    Shape::cone(0.7f, 0.6f)};
  i32 wrong_count = 0;
  for (i32 i = 0; i < 20000; i++) {
    const Shape &a = shapes[i % 5];
    const Shape &b = shapes[i / 5 % 5];
    const Transform pose_a{{}, random.rotation()};
    const Vec3 direction = random.direction();
    const Transform pose_b{direction * random.between(0, 4), random.rotation()};
    const DistanceResult forward = distance(a, pose_a, b, pose_b);
    const DistanceResult backward = distance(b, pose_b, a, pose_a);
    wrong_count += std::fabs(forward.distance - backward.distance) > 1e-4f;
    if (forward.distance < 1e-3f) {
      continue;
    }

    wrong_count += std::fabs(length(forward.point_b - forward.point_a) - forward.distance) > 1e-4f;
    // Moving B by the distance closes the gap, and not earlier. Moving it further need not make the shapes overlap:
    // next to a sharp vertex they can slip past each other.
    const auto moved_back = [&](f32 amount) {
      return Transform{pose_b.position - forward.normal * amount, pose_b.rotation};
    };
    wrong_count += overlaps(a, pose_a, b, moved_back(forward.distance - 1e-3f));
    wrong_count += distance(a, pose_a, b, moved_back(forward.distance)).distance > 1e-4f;
  }
  CHECK(wrong_count == 0);
}

TEST_CASE("Overlap tests of simple shapes agree with their distance")
{
  Random random(77);
  const auto random_pose = [&] {
    const f32 x = random.between(-1, 1);
    const f32 y = random.between(-1, 1);
    const f32 z = random.between(-1, 1);
    return Transform{{x, y, z}, normalize(Quat{y, z, x, random.unit()})};
  };
  const Shape shapes[] = {Shape::sphere(0.4f), Shape::capsule(0.3f, 0.5f), Shape::box({0.3f, 0.5f, 0.4f})};
  i32 overlap_count = 0;
  i32 wrong_count = 0;
  for (i32 i = 0; i < 20000; i++) {
    const Shape &a = shapes[i % 3];
    const Shape &b = shapes[i / 3 % 3];
    const Transform pose_a = random_pose();
    const Transform pose_b = random_pose();
    const f32 gap = distance(a, pose_a, b, pose_b).distance;
    const bool is_overlapping = overlaps(a, pose_a, b, pose_b);
    overlap_count += is_overlapping;
    wrong_count += is_overlapping && gap > 1e-4f;
    wrong_count += !is_overlapping && gap <= 0;
    wrong_count += is_overlapping != overlaps(b, pose_b, a, pose_a);
  }
  CHECK(wrong_count == 0);
  CHECK(overlap_count > 2000);
  CHECK(overlap_count < 18000);
}

TEST_CASE("Meshes overlap shapes that cross their surface")
{
  const Shape ring = torus(48, 24, 2, 0.5f);
  const Shape ball = Shape::sphere(0.2f);
  const Transform on_surface{{2, 0.6f, 0}, {}};
  CHECK(overlaps(ring, {}, ball, on_surface));
  CHECK_FALSE(overlaps(ring, {}, ball, {}));
  CHECK_FALSE(collide(ball, on_surface, ring, {}).empty());
}
