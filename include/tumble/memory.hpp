#pragma once

#include <cstddef>
#include <vector>

namespace tumble {

/// Replacement allocation functions. Both must be set and must be thread safe.
struct MemoryHooks {
  /// Returns null when it runs out of memory.
  void *(*allocate)(std::size_t bytes, std::size_t alignment, void *user) = nullptr;
  void (*release)(void *memory, std::size_t bytes, std::size_t alignment, void *user) = nullptr;
  void *user = nullptr;
};

/// Routes the storage of every Array, which holds all geometry and simulation data, through `hooks`. Call it before
/// creating any shape or world; pass {} to go back to the defaults. Running out of memory ends the program.
void set_memory_hooks(const MemoryHooks &hooks);

namespace detail {

void *allocate(std::size_t bytes);
void release(void *memory, std::size_t bytes) noexcept;

template <class T>
struct HookAllocator {
  using value_type = T;

  HookAllocator() = default;

  template <class U>
  HookAllocator(const HookAllocator<U> &) noexcept
  {
  }

  T *allocate(std::size_t count)
  {
    return static_cast<T *>(detail::allocate(count * sizeof(T)));
  }

  void deallocate(T *memory, std::size_t count) noexcept
  {
    detail::release(memory, count * sizeof(T));
  }

  template <class U>
  bool operator==(const HookAllocator<U> &) const noexcept
  {
    return true;
  }
};

} // namespace detail

/// A std::vector whose storage is 64-byte aligned and comes from the memory hooks.
template <class T>
using Array = std::vector<T, detail::HookAllocator<T>>;

} // namespace tumble
