#pragma once

#include <tumble/types.hpp>
#include <type_traits>

namespace tumble {

/// Room for up to N objects that are written before they are read. A plain array would clear them all first, which
/// takes longer than most of the work that is done with them.
template <class T, i32 N>
class Scratch {
  static_assert(std::is_trivially_copyable_v<T> && std::is_trivially_destructible_v<T>);

public:
  // Leaves the objects uninitialized on purpose.
  Scratch()
  {
  }

  T *data()
  {
    return items_;
  }

  const T *data() const
  {
    return items_;
  }

  T &operator[](i32 index)
  {
    return items_[index];
  }

  const T &operator[](i32 index) const
  {
    return items_[index];
  }

private:
  union {
    T items_[N];
  };
};

} // namespace tumble
