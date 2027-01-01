#pragma once

#include <tumble/types.hpp>
#include <algorithm>
#include <cmath>

// Which of several almost equally good separating axes to use. The bias keeps the choice stable from step to step.
namespace tumble {

/// Faces of B must beat those of A by this fraction of the contact margin.
constexpr f32 face_bias = 0.025f;

/// The separation that an edge axis has to reach. Edges must beat faces clearly, because faces give more contact points
/// and are more stable.
inline f32 edge_threshold(f32 face_separation, f32 margin)
{
  constexpr f32 edge_bias = 0.075f;
  return face_separation + edge_bias * margin + 0.05f * std::fabs(face_separation);
}

} // namespace tumble
