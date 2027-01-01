#include "geometry/surface_raycast.hpp"
#include <bit>
#include <utility>

namespace tumble {
namespace {

// Components of a direction below this count as zero.
constexpr f32 smallest_component = 1e-20f;

struct TriangleHit {
  // The ray ends here; moves closer with every hit.
  f32 t;
  Vec3 normal{};
  i32 triangle = -1;
};

// Twice the signed area that the edge from p to q covers as seen along `direction`. Ordering the operands by position
// makes the triangles on both sides of an edge agree exactly, so no ray slips through between them.
f32 edge_function(Vec3 direction, Vec3 p, Vec3 q)
{
  const bool is_reversed = q.x < p.x || (q.x == p.x && (q.y < p.y || (q.y == p.y && q.z < p.z)));
  return is_reversed ? -dot(direction, cross(p, q)) : dot(direction, cross(q, p));
}

// Updates `hit` when the ray hits the triangle before it ends.
void raycast_triangle(const Ray &ray, const Vec3 corners[3], i32 triangle, RaycastSide side, TriangleHit &hit)
{
  const Vec3 normal = cross(corners[1] - corners[0], corners[2] - corners[0]);
  const f32 speed = dot(normal, ray.direction);
  const bool hits_back = speed > 0;
  const bool is_ignored = speed == 0 || (hits_back && side == RaycastSide::front) ||
    (!hits_back && side == RaycastSide::back);
  if (is_ignored) {
    return;
  }

  const Vec3 a = corners[0] - ray.origin;
  const Vec3 b = corners[1] - ray.origin;
  const Vec3 c = corners[2] - ray.origin;
  const f32 ab = edge_function(ray.direction, a, b);
  const f32 bc = edge_function(ray.direction, b, c);
  const f32 ca = edge_function(ray.direction, c, a);
  const bool is_inside = (ab >= 0 && bc >= 0 && ca >= 0) || (ab <= 0 && bc <= 0 && ca <= 0);
  if (!is_inside) {
    return;
  }

  const f32 t = dot(normal, a) / speed;
  if (t >= 0 && t <= hit.t) {
    hit = {t, normalize(hits_back ? -normal : normal), triangle};
  }
}

} // namespace

std::optional<ShapeHit> raycast_mesh(const Ray &ray, const detail::MeshData &mesh)
{
  // The box tests are done in units of the ray parameter. Zero components become a huge reciprocal of the right sign.
  const auto reciprocal = [](f32 x) {
    return 1.0f / (std::fabs(x) > smallest_component ? x : std::copysign(smallest_component, x));
  };
  const Vec3x8 origin(ray.origin);
  const Vec3x8 inverse(Vec3{reciprocal(ray.direction.x), reciprocal(ray.direction.y), reciprocal(ray.direction.z)});

  struct Entry {
    i32 node;
    f32 t;
  };

  Entry stack[256];
  i32 stack_size = 0;
  stack[stack_size++] = {0, 0};
  TriangleHit hit{ray.max_fraction};
  while (stack_size > 0) {
    const Entry entry = stack[--stack_size];
    if (entry.t > hit.t) {
      continue;
    }

    const WideNode &node = mesh.nodes[entry.node];
    const Float8 x0 = (Float8::load(node.lo[0]) - origin.x) * inverse.x;
    const Float8 x1 = (Float8::load(node.hi[0]) - origin.x) * inverse.x;
    const Float8 y0 = (Float8::load(node.lo[1]) - origin.y) * inverse.y;
    const Float8 y1 = (Float8::load(node.hi[1]) - origin.y) * inverse.y;
    const Float8 z0 = (Float8::load(node.lo[2]) - origin.z) * inverse.z;
    const Float8 z1 = (Float8::load(node.hi[2]) - origin.z) * inverse.z;
    const Float8 enter = max(max(min(x0, x1), min(y0, y1)), max(min(z0, z1), Float8::zero()));
    const Float8 exit = min(min(max(x0, x1), max(y0, y1)), min(max(z0, z1), Float8(hit.t)));
    alignas(32) f32 enter_t[8];
    enter.store(enter_t);

    const i32 first_child = stack_size;
    for (u32 lanes = u32(move_mask(enter <= exit * Float8(1.000001f))); lanes != 0; lanes &= lanes - 1) {
      const i32 lane = std::countr_zero(lanes);
      const i32 child = node.child[lane];
      if (child == WideNode::no_child) {
        continue;
      }

      if (child >= 0) {
        // Keep the children sorted, with the nearest on top.
        i32 slot = stack_size++;
        while (slot > first_child && stack[slot - 1].t < enter_t[lane]) {
          stack[slot] = stack[slot - 1];
          slot--;
        }
        stack[slot] = {child, enter_t[lane]};
        continue;
      }

      const i32 first = ~child;
      for (i32 triangle = first; triangle < first + node.count[lane]; triangle++) {
        Vec3 corners[3];
        mesh.triangle(triangle, corners);
        raycast_triangle(ray, corners, triangle, mesh.options.raycast_side, hit);
      }
    }
  }

  if (hit.triangle < 0) {
    return {};
  }
  const i32 original = i32(mesh.original_triangle[hit.triangle]);
  return ShapeHit{ray.origin + ray.direction * hit.t, hit.normal, hit.t, original};
}

namespace {

// Narrows [enter, exit] to the part of the ray inside the box. Returns false when nothing is left.
bool clip_to_box(const Ray &ray, const Aabb &box, f32 &enter, f32 &exit)
{
  for (i32 axis = 0; axis < 3; axis++) {
    const f32 origin = ray.origin[axis];
    const f32 direction = ray.direction[axis];
    if (std::fabs(direction) < smallest_component) {
      if (origin < box.lo[axis] || origin > box.hi[axis]) {
        return false;
      }
      continue;
    }

    const f32 a = (box.lo[axis] - origin) / direction;
    const f32 b = (box.hi[axis] - origin) / direction;
    enter = std::max(enter, std::min(a, b));
    exit = std::min(exit, std::max(a, b));
  }
  return enter <= exit;
}

// Walks along one axis of the grid.
struct GridAxis {
  f32 ray_origin;
  f32 ray_direction;
  f32 grid_origin;
  f32 cell_size;
  i32 cell_count;
  i32 cell = 0;

  i32 cell_at(f32 position) const
  {
    return std::clamp(i32(std::floor((position - grid_origin) / cell_size)), 0, cell_count - 1);
  }

  // The cells that the ray touches between two fractions. Rounding may put a point close to a border on either side.
  std::pair<i32, i32> cells_between(f32 enter, f32 exit) const
  {
    const f32 a = ray_origin + ray_direction * enter;
    const f32 b = ray_origin + ray_direction * exit;
    const f32 slack = 1e-6f * (std::fabs(ray_origin) + std::fabs(a) + std::fabs(b) + std::fabs(grid_origin));
    return {cell_at(std::min(a, b) - slack), cell_at(std::max(a, b) + slack)};
  }

  // Where the ray leaves the current cell.
  f32 exit_t() const
  {
    if (std::fabs(ray_direction) < smallest_component) {
      return FLT_MAX;
    }
    const i32 border = ray_direction > 0 ? cell + 1 : cell;
    return (grid_origin + cell_size * f32(border) - ray_origin) / ray_direction;
  }

  // Returns false when the ray leaves the grid.
  bool advance()
  {
    cell += ray_direction > 0 ? 1 : -1;
    return cell >= 0 && cell < cell_count;
  }
};

} // namespace

std::optional<ShapeHit> raycast_height_field(const Ray &ray, const detail::HeightFieldData &field)
{
  f32 enter = 0;
  f32 exit = ray.max_fraction;
  const Aabb box = field.box.expanded(1e-4f * length(field.box.half_extents()));
  if (!clip_to_box(ray, box, enter, exit)) {
    return {};
  }

  // Walk the cells that the ray passes over.
  const Vec3 o = ray.origin;
  const Vec3 d = ray.direction;
  GridAxis column{o.x, d.x, field.origin_x, field.cell_x, field.cell_columns()};
  GridAxis row{o.z, d.z, field.origin_z, field.cell_z, field.cell_rows()};
  column.cell = column.cell_at(o.x + d.x * enter);
  row.cell = row.cell_at(o.z + d.z * enter);
  TriangleHit hit{ray.max_fraction};
  const auto visit_cell = [&](i32 column_index, i32 row_index) {
    for (i32 half = 0; half < 2; half++) {
      const i32 triangle = field.triangle_index(column_index, row_index, half);
      Vec3 corners[3];
      field.triangle(triangle, corners);
      raycast_triangle(ray, corners, triangle, field.raycast_side, hit);
    }
    return hit.triangle >= 0;
  };
  // The ray may just miss a cell because of rounding, and then hits one of its neighbours.
  const auto visit_neighbours = [&](f32 cell_enter, f32 cell_exit) {
    const auto [first_column, last_column] = column.cells_between(cell_enter, cell_exit);
    const auto [first_row, last_row] = row.cells_between(cell_enter, cell_exit);
    for (i32 row_index = first_row; row_index <= last_row; row_index++) {
      for (i32 column_index = first_column; column_index <= last_column; column_index++) {
        if (column_index != column.cell || row_index != row.cell) {
          visit_cell(column_index, row_index);
        }
      }
    }
    return hit.triangle >= 0;
  };
  while (true) {
    const f32 column_exit = column.exit_t();
    const f32 row_exit = row.exit_t();
    const f32 cell_exit = std::min(column_exit, row_exit);

    const f32 *const near = field.row_heights(row.cell) + column.cell;
    const f32 *const far = near + field.columns;
    const f32 lowest = std::min(std::min(near[0], far[1]), std::min(near[1], far[0]));
    const f32 highest = std::max(std::max(near[0], far[1]), std::max(near[1], far[0]));
    const f32 enter_y = o.y + d.y * enter;
    const f32 exit_y = o.y + d.y * std::min(cell_exit, exit);
    const f32 slack = 1e-4f * (highest - lowest + std::fabs(enter_y) + std::fabs(exit_y) + field.cell_x);
    const bool may_hit = std::min(enter_y, exit_y) <= highest + slack && std::max(enter_y, exit_y) >= lowest - slack;
    if (may_hit && (visit_cell(column.cell, row.cell) || visit_neighbours(enter, std::min(cell_exit, exit)))) {
      return ShapeHit{o + d * hit.t, hit.normal, hit.t, hit.triangle};
    }

    if (cell_exit >= exit) {
      return {};
    }
    enter = std::max(enter, cell_exit);
    const bool is_inside = column_exit < row_exit ? column.advance() : row.advance();
    if (!is_inside) {
      return {};
    }
  }
}

} // namespace tumble
