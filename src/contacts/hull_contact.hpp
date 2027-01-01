#pragma once

#include "contacts/manifold.hpp"
#include "geometry/hull.hpp"

namespace tumble {

/// A polyhedron moved into another space, with storage for it.
class MovedHull {
public:
  MovedHull() = default;
  MovedHull(const MovedHull &) = delete;
  MovedHull &operator=(const MovedHull &) = delete;

  void set(const HullView &hull, const Transform &pose);

  const HullView &view() const
  {
    return view_;
  }

private:
  alignas(32) f32 vertices_[3][Shape::max_hull_vertices];
  alignas(32) f32 planes_[4][2 * Shape::max_hull_vertices];
  alignas(32) f32 edges_[edge_columns][3 * Shape::max_hull_vertices];
  HullView view_;
};

/// The smallest dot(vertex, direction) of a hull.
f32 lowest_along(const HullView &hull, Vec3 direction);

struct FaceAxis {
  i32 face = 0;
  f32 separation = 0;
};

/// The face of `a` that separates it best from `b`. Stops early once the separation exceeds `limit`.
FaceAxis find_face_axis(const HullView &a, const HullView &b, f32 limit);

struct EdgePairAxis {
  f32 separation = 0;
  // -1 when no pair separates by more than the minimum.
  i32 edge_a = -1;
  i32 edge_b = -1;
  // From A to B.
  Vec3 normal{};

  bool found() const
  {
    return edge_a >= 0;
  }
};

/// The best separating pair of edges among those that separate by more than `minimum`. Stops early above `limit`.
EdgePairAxis find_edge_axis(const HullView &a, const HullView &b, f32 minimum, f32 limit);

LocalManifold edge_contact(const HullView &a, const HullView &b, const EdgePairAxis &axis);

/// Which of the two shapes of a pair provides the reference face.
enum class Reference : u8 {
  a,
  b
};

/// Cuts the face of `incident` that looks most at the reference face off at its sides. Returns an empty manifold when
/// nothing is left.
LocalManifold face_contact(const HullView &reference, i32 face, const HullView &incident, Reference role, f32 margin);

/// A triangle of a surface, of which only the front collides.
struct TriangleFace {
  const Vec3 *corners;
  Vec3 normal;
};

/// As above, between a hull A and a triangle B.
FaceAxis find_face_axis(const HullView &hull, const TriangleFace &triangle, f32 limit);
LocalManifold face_contact(const HullView &hull, i32 face, const TriangleFace &incident, f32 margin);
LocalManifold face_contact(const TriangleFace &reference, const HullView &incident, f32 margin);

/// As above. Considers only the triangle edges whose bits are set in `edges`.
EdgePairAxis find_edge_axis(const HullView &hull, const TriangleFace &triangle, u32 edges, f32 minimum, f32 limit);
LocalManifold edge_contact(const HullView &hull, const TriangleFace &triangle, const EdgePairAxis &axis);

/// Contact between two polyhedra in the same space.
LocalManifold collide_hulls(const HullView &a, const HullView &b, f32 margin, SeparatingAxis &last_axis);

} // namespace tumble
