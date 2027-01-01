#include <tumble/cpu.hpp>

// This file is compiled without AVX2, so that it runs on every processor. It must not use inline functions of other
// headers, not even of the standard library: the linker keeps one copy of each, which may be one with AVX2.

#if defined(__x86_64__) || defined(_M_X64) || defined(__i386__) || defined(_M_IX86)
#define TUMBLE_X86 1
#if defined(_MSC_VER)
#include <intrin.h>
#else
#include <cpuid.h>
#endif
#else
#define TUMBLE_X86 0
#endif

namespace tumble {

#if TUMBLE_X86 && !defined(TUMBLE_FORCE_SCALAR)

namespace {

struct CpuidResult {
  unsigned eax = 0;
  unsigned ebx = 0;
  unsigned ecx = 0;
  unsigned edx = 0;
};

// Zeros when the processor doesn't know the leaf.
CpuidResult cpuid(unsigned leaf)
{
#if defined(_MSC_VER)
  // Leaves from 0x80000000 on are counted on their own.
  int registers[4];
  __cpuid(registers, int(leaf & 0x80000000u));
  if (unsigned(registers[0]) < leaf) {
    return {};
  }
  __cpuidex(registers, int(leaf), 0);
  return {unsigned(registers[0]), unsigned(registers[1]), unsigned(registers[2]), unsigned(registers[3])};
#else
  CpuidResult result;
  const bool is_known = __get_cpuid_count(leaf, 0, &result.eax, &result.ebx, &result.ecx, &result.edx) != 0;
  return is_known ? result : CpuidResult{};
#endif
}

// The registers that the operating system saves when it switches threads. Needs OSXSAVE.
unsigned saved_registers()
{
#if defined(_MSC_VER) && !defined(__clang__)
  return unsigned(_xgetbv(0));
#else
  // The intrinsic would need a compiler flag.
  unsigned low = 0;
  unsigned high = 0;
  __asm__("xgetbv" : "=a"(low), "=d"(high) : "c"(0));
  return low;
#endif
}

} // namespace

bool is_cpu_supported() noexcept
{
  constexpr unsigned fma = 1u << 12;
  constexpr unsigned osxsave = 1u << 27;
  constexpr unsigned avx = 1u << 28;
  constexpr unsigned avx2 = 1u << 5;
  constexpr unsigned sse_and_avx_registers = 2 | 4;

  constexpr unsigned basic_features = fma | osxsave | avx;
  if ((cpuid(1).ecx & basic_features) != basic_features) {
    return false;
  }
  const bool are_registers_saved = (saved_registers() & sse_and_avx_registers) == sse_and_avx_registers;
  if (!are_registers_saved) {
    return false;
  }

#if defined(_MSC_VER)
  // /arch:AVX2 also lets the compiler use these, which every processor with AVX2 and FMA should have. Virtual machines
  // may hide them.
  constexpr unsigned bmi1 = 1u << 3;
  constexpr unsigned bmi2 = 1u << 8;
  constexpr unsigned lzcnt = 1u << 5;
  constexpr unsigned extended_features = avx2 | bmi1 | bmi2;
  const bool has_lzcnt = (cpuid(0x80000001u).ecx & lzcnt) != 0;
#else
  constexpr unsigned extended_features = avx2;
  constexpr bool has_lzcnt = true;
#endif
  return has_lzcnt && (cpuid(7).ebx & extended_features) == extended_features;
}

#else

bool is_cpu_supported() noexcept
{
  return true;
}

#endif

} // namespace tumble
