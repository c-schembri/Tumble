#include <tumble/contract.hpp>
#include <tumble/result.hpp>
#include <atomic>
#include <cstdlib>

namespace tumble {
namespace {

// Null for the default.
std::atomic<ContractHandler> active_handler{nullptr};

} // namespace

void set_contract_handler(ContractHandler handler) noexcept
{
  active_handler.store(handler);
}

void detail::contract_failed(const char *reason, std::source_location location) noexcept
{
  // A handler that breaks a contract itself must not be called again and again.
  static thread_local bool is_handling = false;
  const ContractHandler handler = active_handler.load();
  if (handler != nullptr && !is_handling) {
    is_handling = true;
    handler(reason, location);
  } else {
    std::fprintf(stderr, "Tumble contract: %s (%s:%u)\n", reason, location.file_name(), location.line());
    std::fflush(stderr);
  }
  std::abort();
}

int report_error(const Error &error, std::FILE *stream) noexcept
{
  std::fprintf(stream, "%s: %s\n", error.category().name(), error.message().c_str());
  return 1;
}

} // namespace tumble
