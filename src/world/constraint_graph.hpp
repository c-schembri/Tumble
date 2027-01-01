#pragma once

#include <tumble/memory.hpp>
#include <tumble/types.hpp>

namespace tumble {

// Constraints of one color share no dynamic body, so they can be solved at the same time.
constexpr i32 color_count = 64;
/// Holds the constraints that found no free color. They are solved one by one.
constexpr i32 overflow_color = color_count;

struct ManifoldRef {
  i32 contact;
  i32 slot;
};

struct Color {
  // The first list has the manifolds that never have more than one point.
  Array<ManifoldRef> contacts[2];
  Array<i32> joints;

  bool empty() const
  {
    return contacts[0].empty() && contacts[1].empty() && joints.empty();
  }
};

} // namespace tumble
