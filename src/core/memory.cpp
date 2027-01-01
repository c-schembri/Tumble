#include <tumble/detail/contract.hpp>
#include <tumble/memory.hpp>
#include <new>

namespace tumble {
namespace {

// One cache line, which also suits every SIMD type.
constexpr std::size_t array_alignment = 64;

void *default_allocate(std::size_t bytes, std::size_t alignment, void *)
{
  return ::operator new(bytes, std::align_val_t(alignment), std::nothrow);
}

void default_release(void *memory, std::size_t, std::size_t alignment, void *)
{
  ::operator delete(memory, std::align_val_t(alignment));
}

constexpr MemoryHooks default_hooks{default_allocate, default_release, nullptr};

MemoryHooks active_hooks = default_hooks;

} // namespace

void set_memory_hooks(const MemoryHooks &hooks)
{
  const bool has_allocate = hooks.allocate != nullptr;
  const bool has_release = hooks.release != nullptr;
  detail::require(has_allocate == has_release, "memory hooks need both allocate and release");
  active_hooks = has_allocate ? hooks : default_hooks;
}

void *detail::allocate(std::size_t bytes)
{
  void *memory = active_hooks.allocate(bytes, array_alignment, active_hooks.user);
  require(memory != nullptr, "out of memory");
  return memory;
}

void detail::release(void *memory, std::size_t bytes) noexcept
{
  active_hooks.release(memory, bytes, array_alignment, active_hooks.user);
}

} // namespace tumble
