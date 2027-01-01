#include "geometry/surface.hpp"

namespace tumble {
namespace {

constexpr EdgeFlags edge_0 = 1;
constexpr EdgeFlags edge_1 = 2;
constexpr EdgeFlags edge_2 = 4;

// Slopes of one triangle in every cell of a row.
class Slopes {
public:
  explicit Slopes(i32 count) : x(std::size_t(count)), z(std::size_t(count)), squared_length(std::size_t(count))
  {
  }

  void set(i32 index, f32 slope_x, f32 slope_z)
  {
    x[index] = slope_x;
    z[index] = slope_z;
    squared_length[index] = 1 + slope_x * slope_x + slope_z * slope_z;
  }

  Array<f32> x;
  Array<f32> z;
  // Of the normal (-x, 1, -z).
  Array<f32> squared_length;
};

} // namespace

// Triangle 0 of a cell has the corners (0, 0), (0, 1), (1, 0) and triangle 1 has (1, 0), (0, 1), (1, 1), given as
// column and row.
void detail::HeightFieldData::triangle(i32 index, Vec3 corners[3]) const
{
  const i32 cell = index / 2;
  const i32 column = cell % cell_columns();
  const i32 row = cell / cell_columns();
  if (index % 2 == 0) {
    corners[0] = point(column, row);
    corners[1] = point(column, row + 1);
    corners[2] = point(column + 1, row);
  } else {
    corners[0] = point(column + 1, row);
    corners[1] = point(column, row + 1);
    corners[2] = point(column + 1, row + 1);
  }
}

// An edge is convex when the slope falls across it, and sharp when the normals on both sides differ enough.
void detail::HeightFieldData::classify_edges()
{
  const f32 cos_smooth = detail::sine_cosine(smooth_edge_angle).cosine;
  cos_smooth_edge = detail::sine_cosine(smooth_edge_angle * 1.1f).cosine;
  const f32 squared_cos = cos_smooth * cos_smooth;
  const auto is_sharp = [&](const Slopes &a, i32 i, const Slopes &b, i32 j) {
    const f32 alignment = a.x[i] * b.x[j] + a.z[i] * b.z[j] + 1;
    const f32 squared_lengths = a.squared_length[i] * b.squared_length[j];
    const f32 squared_alignment = alignment * alignment;
    if (cos_smooth > 0) {
      return alignment <= 0 || squared_alignment < squared_cos * squared_lengths;
    }
    return alignment < 0 && squared_alignment > squared_cos * squared_lengths;
  };

  const i32 last_column = cell_columns() - 1;
  const i32 last_row = cell_rows() - 1;
  const f32 per_x = 1 / cell_x;
  const f32 per_z = 1 / cell_z;
  Slopes lower(cell_columns());
  Slopes upper(cell_columns());
  Slopes previous_upper(cell_columns());
  active_edges.assign(std::size_t(triangle_count()), 0);

  for (i32 row = 0; row <= last_row; row++) {
    const f32 *const near = row_heights(row);
    const f32 *const far = near + columns;
    for (i32 column = 0; column <= last_column; column++) {
      const i32 next = column + 1;
      lower.set(column, (near[next] - near[column]) * per_x, (far[column] - near[column]) * per_z);
      upper.set(column, (far[next] - far[column]) * per_x, (far[next] - near[next]) * per_z);
    }

    EdgeFlags *const row_flags = &active_edges[triangle_index(0, row, 0)];
    for (i32 column = 0; column <= last_column; column++) {
      const i32 next = column + 1;
      EdgeFlags &lower_flags = row_flags[column * 2];
      EdgeFlags &upper_flags = row_flags[column * 2 + 1];

      const bool diagonal_is_convex = far[next] < near[next] + far[column] - near[column];
      if (diagonal_is_convex && is_sharp(lower, column, upper, column)) {
        lower_flags |= edge_1;
        upper_flags |= edge_0;
      }

      // Edges on the border of the field are always active.
      if (column == 0) {
        lower_flags |= edge_0;
      } else if (lower.x[column] < upper.x[column - 1] && is_sharp(lower, column, upper, column - 1)) {
        lower_flags |= edge_0;
        row_flags[column * 2 - 1] |= edge_2;
      }
      if (column == last_column) {
        upper_flags |= edge_2;
      }

      if (row == 0) {
        lower_flags |= edge_2;
      } else if (lower.z[column] < previous_upper.z[column] && is_sharp(lower, column, previous_upper, column)) {
        lower_flags |= edge_2;
        active_edges[triangle_index(column, row - 1, 1)] |= edge_1;
      }
      if (row == last_row) {
        upper_flags |= edge_1;
      }
    }
    std::swap(upper, previous_upper);
  }
}

Result<std::shared_ptr<detail::HeightFieldData>> build_height_field(const HeightFieldOptions &options)
{
  if (options.columns < 2 || options.rows < 2) {
    return std::unexpected(make_error_code(ShapeError::too_few_samples));
  }
  if (options.heights.size() != std::size_t(options.columns) * std::size_t(options.rows)) {
    return std::unexpected(make_error_code(ShapeError::wrong_sample_count));
  }
  const bool has_cells = is_finite(options.scale) && options.scale.x > 0 && options.scale.z > 0;
  if (!has_cells) {
    return std::unexpected(make_error_code(ShapeError::bad_scale));
  }

  auto field = detail::make_shared<detail::HeightFieldData>();
  field->columns = options.columns;
  field->rows = options.rows;
  field->raycast_side = options.raycast_side;
  field->smooth_edge_angle = options.smooth_edge_angle;
  field->cell_x = options.scale.x;
  field->cell_z = options.scale.z;
  field->origin_x = -0.5f * field->cell_x * f32(field->cell_columns());
  field->origin_z = -0.5f * field->cell_z * f32(field->cell_rows());

  f32 lowest = FLT_MAX;
  f32 highest = -FLT_MAX;
  field->heights.reserve(options.heights.size());
  for (const f32 sample : options.heights) {
    const f32 height = sample * options.scale.y;
    if (!std::isfinite(height)) {
      return std::unexpected(make_error_code(ShapeError::not_finite));
    }
    field->heights.push_back(height);
    lowest = std::min(lowest, height);
    highest = std::max(highest, height);
  }
  field->box = {{field->origin_x, lowest, field->origin_z}, {-field->origin_x, highest, -field->origin_z}};
  field->classify_edges();
  return field;
}

} // namespace tumble
