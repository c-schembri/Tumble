#pragma once

#include <source_location>

namespace tumble {

/// Receives what was done wrong and where Tumble noticed it. `reason` is only valid during the call.
using ContractHandler = void (*)(const char *reason, std::source_location location);

/// Calls `handler` instead of printing to stderr when the calling code made a mistake or memory ran out, for example to
/// write a crash report where there is no console. Pass {} to go back to printing.
///
/// The program aborts when the handler returns. The handler is called on the thread that noticed the mistake, which may
/// be a worker thread, and by several threads at once if they fail together. It should not use the world, which may be
/// in the middle of a step, and cannot count on free memory.
void set_contract_handler(ContractHandler handler) noexcept;

} // namespace tumble
