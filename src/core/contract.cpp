#include <tumble/result.hpp>
#include <cstdlib>

namespace tumble {

void detail::contract_failed(const char *reason, std::source_location location) noexcept
{
  std::fprintf(stderr, "Tumble contract: %s (%s:%u)\n", reason, location.file_name(), location.line());
  std::fflush(stderr);
  std::abort();
}

int report_error(const Error &error, std::FILE *stream) noexcept
{
  std::fprintf(stream, "%s: %s\n", error.category().name(), error.message().c_str());
  return 1;
}

} // namespace tumble
