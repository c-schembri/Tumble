#include "contacts/axis_bias.hpp"
#include "contacts/hull_contact.hpp"
#include "contacts/triangle_batch.hpp"
#include "core/scratch.hpp"
#include "geometry/small_hull.hpp"
#include "geometry/surface.hpp"

namespace tumble {
namespace {

LocalManifold collide_hull_triangle(const HullView &hull, const Triangle &triangle, f32 margin)
{
  // Try the front face first, because it rejects most candidates.
  const f32 front = lowest_along(hull, triangle.normal) - dot(triangle.normal, triangle.corners[0]);
  if (front > margin) {
    return {};
  }

  const TriangleFace face{triangle.corners, triangle.normal};
  const FaceAxis hull_face = find_face_axis(hull, face, margin);
  if (hull_face.separation > margin) {
    return {};
  }

  const Vec3 hull_normal = hull.normal(hull_face.face);
  const bool use_hull_face = hull_face.separation > front + face_bias * margin && dot(hull_normal, triangle.normal) < 0;
  const f32 face_separation = use_hull_face ? hull_face.separation : front;
  const f32 minimum = std::min(edge_threshold(face_separation, margin), margin);
  const EdgePairAxis edges = find_edge_axis(hull, face, triangle.active_edges, minimum, margin);
  if (edges.found() && edges.separation > margin) {
    return {};
  }
  if (edges.found() && triangle.allows(-edges.normal)) {
    return edge_contact(hull, face, edges);
  }

  if (use_hull_face && triangle.allows(-hull_normal)) {
    const LocalManifold manifold = face_contact(hull, hull_face.face, face, margin);
    if (manifold.count > 0) {
      return manifold;
    }
  }
  return face_contact(face, hull, margin);
}

// A core that passes through the triangle, or nearly so.
LocalManifold collide_deep_triangle(const RoundCore &core, const Triangle &triangle, f32 margin)
{
  SmallHull triangle_hull;
  triangle_hull.set_triangle(triangle.corners, triangle.normal);
  PointCloud cloud;
  cloud.set_points(triangle.corners, 3, 0);
  return collide_round_hull(core, triangle_hull.view(), cloud, HullKind::triangle, margin);
}

LocalManifold collide_round_triangle(
  const RoundCore &core,
  const Triangle &triangle,
  const CoreContact &contact,
  f32 margin)
{
  const f32 distance = length(contact.on_other - contact.on_core);
  LocalManifold manifold;
  if (!(distance > deep_core_distance * core.radius)) {
    manifold = collide_deep_triangle(core, triangle, margin);
  } else {
    const bool lies_flat = core.count == 2 && -dot(contact.normal, triangle.normal) > cos_face_contact;
    if (lies_flat) {
      manifold = collide_core_face(core, {triangle.normal, {triangle.corners, 3}}, margin);
    }
    if (manifold.count == 0) {
      manifold = touch_core(core, contact);
    }
  }
  if (manifold.count == 0) {
    return manifold;
  }

  const f32 alignment = -dot(manifold.normal, triangle.normal);
  const bool is_face_contact = alignment >= cos_face_contact;
  if (is_face_contact || triangle.allows(-manifold.normal)) {
    return manifold;
  }

  const bool rolls_over_smooth_edge = alignment >= triangle.cos_smooth;
  if (rolls_over_smooth_edge) {
    manifold.normal = -triangle.normal;
  } else {
    manifold.count = 0;
  }
  return manifold;
}

// Merges the contacts with triangles by their normal, so that a flat region yields one manifold no matter how it is
// tessellated.
class ContactClusters {
public:
  explicit ContactClusters(f32 weld_distance2) : squared_weld_distance_(weld_distance2)
  {
  }

  void add(const LocalManifold &manifold, i32 triangle);

  i32 extract(LocalManifold (&manifolds)[manifold_limit]) const
  {
    for (i32 i = 0; i < count_; i++) {
      manifolds[i].normal = clusters_[i].normal;
      manifolds[i].set_points(clusters_[i].points.data(), clusters_[i].point_count);
    }
    return count_;
  }

private:
  static constexpr i32 point_limit = 32;

  struct Cluster {
    Vec3 normal;
    f32 deepest = FLT_MAX;
    i32 point_count = 0;
    Scratch<LocalPoint, point_limit> points;
  };

  Cluster *find_cluster(Vec3 normal, f32 deepest);
  void add_point(Cluster &cluster, const LocalPoint &point) const;

  f32 squared_weld_distance_;
  Cluster clusters_[manifold_limit];
  i32 count_ = 0;
};

// Returns null when all clusters are in use and deeper.
ContactClusters::Cluster *ContactClusters::find_cluster(Vec3 normal, f32 deepest)
{
  for (i32 i = 0; i < count_; i++) {
    if (dot(clusters_[i].normal, normal) > 0.995f) {
      return &clusters_[i];
    }
  }

  Cluster *cluster = nullptr;
  if (count_ < manifold_limit) {
    cluster = &clusters_[count_++];
  } else {
    cluster = std::max_element(clusters_, clusters_ + manifold_limit, [](const Cluster &a, const Cluster &b) {
      return a.deepest < b.deepest;
    });
    if (cluster->deepest <= deepest) {
      return nullptr;
    }
  }
  cluster->normal = normal;
  cluster->deepest = FLT_MAX;
  cluster->point_count = 0;
  return cluster;
}

void ContactClusters::add(const LocalManifold &manifold, i32 triangle)
{
  f32 deepest = FLT_MAX;
  for (i32 i = 0; i < manifold.count; i++) {
    deepest = std::min(deepest, manifold.points[i].separation);
  }

  Cluster *const cluster = find_cluster(manifold.normal, deepest);
  if (!cluster) {
    return;
  }
  if (deepest < cluster->deepest) {
    cluster->deepest = deepest;
    cluster->normal = manifold.normal;
  }
  for (i32 i = 0; i < manifold.count; i++) {
    LocalPoint point = manifold.points[i];
    point.id = mix_ids(u32(triangle), point.id, 0);
    add_point(*cluster, point);
  }
}

void ContactClusters::add_point(Cluster &cluster, const LocalPoint &point) const
{
  // Neighbouring triangles repeat the points on their shared edge.
  for (i32 i = 0; i < cluster.point_count; i++) {
    LocalPoint &existing = cluster.points[i];
    if (length_squared(existing.position - point.position) < squared_weld_distance_) {
      if (point.separation < existing.separation) {
        existing = point;
      }
      return;
    }
  }

  if (cluster.point_count == point_limit) {
    LocalManifold reduced;
    reduced.normal = cluster.normal;
    reduced.set_points(cluster.points.data(), cluster.point_count);
    std::copy_n(reduced.points, reduced.count, cluster.points.data());
    cluster.point_count = reduced.count;
  }
  cluster.points[cluster.point_count++] = point;
}

void collide_round_batch(
  const RoundCore &core,
  const TriangleBatch &batch,
  f32 cos_smooth,
  f32 margin,
  ContactClusters &clusters)
{
  CoreDistances closest;
  find_core_distances(core, batch, core.radius + margin, closest);
  for (u32 lanes = closest.lanes; lanes != 0; lanes &= lanes - 1) {
    const i32 lane = std::countr_zero(lanes);
    const auto vector_at = [&](const f32(&vectors)[3][8]) {
      return Vec3{vectors[0][lane], vectors[1][lane], vectors[2][lane]};
    };
    const Vec3 corners[3] = {batch.corner(0, lane), batch.corner(1, lane), batch.corner(2, lane)};
    const Triangle triangle{corners, vector_at(closest.triangle_normal), batch.active_edges[lane], cos_smooth};
    const Vec3 on_core = vector_at(closest.on_core);
    const Vec3 on_triangle = vector_at(closest.on_triangle);
    const CoreContact contact{on_core, on_triangle, (on_triangle - on_core) * (1 / closest.distance[lane])};
    const LocalManifold manifold = collide_round_triangle(core, triangle, contact, margin);
    if (manifold.count > 0) {
      clusters.add(manifold, batch.index[lane]);
    }
  }
}

void collide_round_surface(
  const Shape &round,
  const Shape &surface,
  const Transform &round_to_surface,
  f32 margin,
  const Aabb &box,
  ContactClusters &clusters)
{
  const RoundCore core(round, round_to_surface);
  const f32 cos_smooth = cos_smooth_edge(surface);
  TriangleBatch batch;
  for_each_triangle(surface, box, [&](i32 index, const Vec3(&corners)[3], EdgeFlags active_edges) {
    batch.add(index, corners, active_edges);
    if (batch.count == 8) {
      collide_round_batch(core, batch, cos_smooth, margin, clusters);
      batch.count = 0;
    }
    return true;
  });
  if (batch.count > 0) {
    collide_round_batch(core, batch, cos_smooth, margin, clusters);
  }
}

void collide_hull_batch(
  const HullView &hull,
  const OrientedBox &box,
  const TriangleBatch &batch,
  f32 cos_smooth,
  f32 margin,
  ContactClusters &clusters)
{
  alignas(32) f32 normals[3][8];
  for (u32 lanes = find_touched_triangles(box, hull.center, batch, margin, normals); lanes != 0; lanes &= lanes - 1) {
    const i32 lane = std::countr_zero(lanes);
    const Vec3 corners[3] = {batch.corner(0, lane), batch.corner(1, lane), batch.corner(2, lane)};
    const Vec3 normal{normals[0][lane], normals[1][lane], normals[2][lane]};
    const Triangle triangle{corners, normal, batch.active_edges[lane], cos_smooth};
    const LocalManifold manifold = collide_hull_triangle(hull, triangle, margin);
    if (manifold.count > 0) {
      clusters.add(manifold, batch.index[lane]);
    }
  }
}

void collide_hull_surface(
  const Shape &convex,
  const Shape &surface,
  const Transform &convex_to_surface,
  f32 margin,
  const Aabb &box,
  ContactClusters &clusters)
{
  // Most boxes around shapes touch no triangle at all, so the hull is moved only when the first one is found.
  MovedHull hull;
  bool has_hull = false;
  const auto prepare_hull = [&] {
    if (convex.type() == ShapeType::box) {
      SmallHull box_hull;
      box_hull.set_box(convex.half_extents());
      hull.set(box_hull.view(), convex_to_surface);
    } else {
      hull.set(convex.hull_data()->view(), convex_to_surface);
    }
    has_hull = true;
  };

  const OrientedBox oriented_box(convex.bounds(), convex_to_surface);
  const f32 cos_smooth = cos_smooth_edge(surface);
  TriangleBatch batch;
  const auto collide_batch = [&] {
    if (!has_hull) {
      prepare_hull();
    }
    collide_hull_batch(hull.view(), oriented_box, batch, cos_smooth, margin, clusters);
    batch.count = 0;
  };
  for_each_triangle(surface, box, [&](i32 index, const Vec3(&corners)[3], EdgeFlags active_edges) {
    batch.add(index, corners, active_edges);
    if (batch.count == 8) {
      collide_batch();
    }
    return true;
  });
  if (batch.count > 0) {
    collide_batch();
  }
}

} // namespace

i32 collide_surface(
  const Shape &convex,
  const Shape &surface,
  const Transform &convex_to_surface,
  f32 margin,
  LocalManifold (&manifolds)[manifold_limit])
{
  const Aabb box = convex.bounds(convex_to_surface).expanded(margin);
  ContactClusters clusters(1e-6f * length_squared(box.hi - box.lo));
  const bool is_round = convex.type() <= ShapeType::capsule;
  if (is_round) {
    collide_round_surface(convex, surface, convex_to_surface, margin, box, clusters);
  } else {
    collide_hull_surface(convex, surface, convex_to_surface, margin, box, clusters);
  }
  return clusters.extract(manifolds);
}

} // namespace tumble
