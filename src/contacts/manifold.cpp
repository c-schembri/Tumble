#include "contacts/manifold.hpp"
#include <algorithm>

namespace tumble {
namespace {

// Picks up to four points that keep an object as stable as all of them would. Unused entries are -1.
class PointSelection {
public:
  PointSelection(const LocalPoint *points, i32 count, Vec3 normal) : points_(points), count_(count), normal_(normal)
  {
    select_deepest();
    select_farthest();
    select_widest();
  }

  // The deepest point, the one farthest from it, and one on each side of the line between them.
  i32 deepest = 0;
  i32 farthest = -1;
  i32 left = -1;
  i32 right = -1;

private:
  // Twice the signed area of the triangle between two selected points and another one.
  f32 area(i32 from, i32 to, i32 point) const
  {
    const Vec3 edge = points_[to].position - points_[from].position;
    return dot(cross(edge, points_[point].position - points_[from].position), normal_);
  }

  void select_deepest()
  {
    for (i32 i = 1; i < count_; i++) {
      if (points_[i].separation < points_[deepest].separation - 1e-5f) {
        deepest = i;
      }
    }
  }

  void select_farthest()
  {
    f32 best_distance = -1;
    for (i32 i = 0; i < count_; i++) {
      const f32 distance = length_squared(points_[i].position - points_[deepest].position);
      if (i != deepest && distance > best_distance) {
        best_distance = distance;
        farthest = i;
      }
    }
  }

  void select_widest()
  {
    f32 left_area = 0;
    f32 right_area = 0;
    for (i32 i = 0; i < count_; i++) {
      if (i == deepest || i == farthest) {
        continue;
      }

      const f32 point_area = area(deepest, farthest, i);
      if (point_area > left_area) {
        left_area = point_area;
        left = i;
      }
      if (point_area < right_area) {
        right_area = point_area;
        right = i;
      }
    }

    // When everything lies on one side, take the point farthest outside the triangle found so far instead.
    if (left >= 0 && right < 0) {
      right = select_outside(left, 1);
    } else if (right >= 0 && left < 0) {
      left = select_outside(right, -1);
    }
  }

  // `orientation` is 1 when deepest, farthest, third run counter-clockwise and -1 otherwise.
  i32 select_outside(i32 third, f32 orientation) const
  {
    i32 best = -1;
    f32 best_area = 0;
    for (i32 i = 0; i < count_; i++) {
      if (i == deepest || i == farthest || i == third) {
        continue;
      }

      const f32 second_edge = orientation * area(farthest, third, i);
      const f32 third_edge = orientation * area(third, deepest, i);
      const f32 outside_area = std::min(second_edge, third_edge);
      if (outside_area < best_area) {
        best_area = outside_area;
        best = i;
      }
    }
    return best;
  }

  const LocalPoint *points_;
  i32 count_;
  Vec3 normal_;
};

} // namespace

void LocalManifold::set_point(Vec3 contact_normal, Vec3 on_a, Vec3 on_b, u32 id)
{
  normal = contact_normal;
  count = 1;
  points[0] = {(on_a + on_b) * 0.5f, dot(on_b - on_a, contact_normal), id};
}

void LocalManifold::set_points(const LocalPoint *candidates, i32 candidate_count)
{
  if (candidate_count <= 4) {
    std::copy_n(candidates, candidate_count, points);
    count = candidate_count;
    return;
  }

  const PointSelection selection(candidates, candidate_count, normal);
  count = 0;
  for (const i32 index : {selection.deepest, selection.farthest, selection.left, selection.right}) {
    if (index >= 0) {
      points[count++] = candidates[index];
    }
  }
}

} // namespace tumble
