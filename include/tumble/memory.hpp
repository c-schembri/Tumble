#pragma once

#include <cstddef>
#include <memory>
#include <utility>
#include <vector>

namespace tumble {

/// Replacement allocation functions. Both must be set and must be thread safe.
struct MemoryHooks {
  /// Returns null when it runs out of memory.
  void *(*allocate)(std::size_t bytes, std::size_t alignment, void *user) = nullptr;
  void (*release)(void *memory, std::size_t bytes, std::size_t alignment, void *user) = nullptr;
  void *user = nullptr;
};

/// Routes all memory of Tumble through `hooks`, except the little that starting a thread takes. Call it before creating
/// any shape or world; pass {} to go back to the defaults. Running out of memory is a broken contract, so it ends the
/// program. See set_contract_handler().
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

/// Like std::make_shared(), but with memory from the hooks.
template <class T, class... Arguments>
std::shared_ptr<T> make_shared(Arguments &&...arguments)
{
  return std::allocate_shared<T>(HookAllocator<T>(), std::forward<Arguments>(arguments)...);
}

/// Base of classes whose `new` takes memory from the hooks.
struct HookAllocated {
  static void *operator new(std::size_t bytes)
  {
    return allocate(bytes);
  }

  static void operator delete(void *memory, std::size_t bytes) noexcept
  {
    release(memory, bytes);
  }
};

} // namespace detail

/// A std::vector whose storage is 64-byte aligned and comes from the memory hooks.
template <class T>
using Array = std::vector<T, detail::HookAllocator<T>>;

} // namespace tumble
