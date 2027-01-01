#pragma once

#include <source_location>

namespace tumble::detail {

/// Passes the broken contract to the contract handler and aborts.
[[noreturn]] void contract_failed(const char *reason, std::source_location location) noexcept;

// Checks what only a mistake in the calling code can break. Input that may legitimately be bad returns a Result
// instead.
inline void require(
  bool condition,
  const char *reason,
  std::source_location location = std::source_location::current()) noexcept
{
  if (!condition) [[unlikely]] {
    contract_failed(reason, location);
  }
}

} // namespace tumble::detail
