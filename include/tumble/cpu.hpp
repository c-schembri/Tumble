#pragma once

namespace tumble {

/// Whether this processor and operating system can run Tumble as it was compiled. Always true when Tumble was compiled
/// with TUMBLE_AVX2 off; otherwise they must support AVX2 and FMA. Call it before anything else of Tumble, which would
/// crash on an unsuitable processor.
bool is_cpu_supported() noexcept;

} // namespace tumble
