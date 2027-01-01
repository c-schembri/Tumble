#pragma once

#include <tumble/math.hpp>

namespace tumble {

/// Returns zero when the matrix has no positive determinant.
Mat3 inverse(const Mat3 &m);

/// Whether a matrix could be the inertia of a body that is free to rotate.
bool is_usable_inertia(const Mat3 &inertia);

/// Whether the inertia differs so little between axes that a free body spins steadily around any of them.
bool is_nearly_uniform(const Mat3 &inertia);

} // namespace tumble
