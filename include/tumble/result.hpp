#pragma once

#include <tumble/detail/contract.hpp>
#include <cstdio>
#include <expected>
#include <system_error>

namespace tumble {

using Error = std::error_code;

/// The value of an operation that can fail, or the reason it failed.
template <class T>
using Result = std::expected<T, Error>;

/// Prints `error` and returns 1, which suits `return report_error(...)` in main().
int report_error(const Error &error, std::FILE *stream = stderr) noexcept;

template <class T>
[[nodiscard]] int report_error(const Result<T> &result, std::FILE *stream = stderr) noexcept
{
  detail::require(!result.has_value(), "report_error() needs a failed Result; check it first");
  return report_error(result.error(), stream);
}

} // namespace tumble
