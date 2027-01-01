#pragma once

#include <tumble/types.hpp>

// The functions of the standard library round differently on every system, and simulations would drift apart. These use
// only operations whose results are the same everywhere. They are at least as accurate as single precision allows.
namespace tumble::detail {

struct SineCosine {
  f32 sine = 0;
  f32 cosine = 1;
};

/// Of any angle in radians up to a few million.
SineCosine sine_cosine(f32 angle);

/// The angle of the point (x, y), from -pi to pi. 0 for the origin.
f32 arc_tangent(f32 y, f32 x);

/// For a sine from -1 to 1.
f32 arc_sine(f32 sine);

} // namespace tumble::detail
