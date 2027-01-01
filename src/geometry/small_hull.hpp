#pragma once

#include "geometry/hull.hpp"

namespace tumble {

/// A box or a two-sided triangle expanded to a polyhedron, with storage for it.
class SmallHull {
public:
  SmallHull() = default;
  SmallHull(const SmallHull &) = delete;
  SmallHull &operator=(const SmallHull &) = delete;

  void set_box(Vec3 half_extents);
  void set_triangle(const Vec3 corners[3], Vec3 normal);

  const HullView &view() const
  {
    return view_;
  }

private:
  void connect_view(i32 vertex_count, i32 face_count, i32 edge_count);

  alignas(32) f32 vertices_[3][8];
  alignas(32) f32 planes_[4][8];
  alignas(32) f32 edges_[edge_columns][16];
  HullView view_;
};

} // namespace tumble
