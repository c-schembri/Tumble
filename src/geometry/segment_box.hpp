#pragma once

#include <tumble/math.hpp>

namespace tumble {

/// The closest points of a segment and a solid box around the origin.
struct SegmentBoxDistance {
  /// 0 when the segment passes through the box. The points mean nothing then.
  f32 squared_distance = 0;
  Vec3 on_segment{};
  Vec3 on_box{};
};

SegmentBoxDistance segment_box_distance(Vec3 start, Vec3 end, Vec3 half_extents);

} // namespace tumble
