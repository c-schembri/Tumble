#pragma once

#include <tumble/types.hpp>
#include <atomic>
#include <memory>
#include <thread>
#include <type_traits>
#include <vector>

namespace tumble {

/// A fork-join thread pool tuned for the many short parallel loops of a physics step.
///
/// Every loop is cut into chunks and every participating thread owns a fixed run of them, so in repeated loops over the
/// same data a thread keeps meeting what is already in its cache. Threads that finish early take chunks from the
/// others.
class JobPool {
public:
  /// `threads` counts the calling thread, so 1 means no worker threads at all.
  explicit JobPool(i32 threads);
  ~JobPool();

  JobPool(const JobPool &) = delete;
  JobPool &operator=(const JobPool &) = delete;

  i32 thread_count() const
  {
    return i32(workers_.size()) + 1;
  }

  /// Calls work(begin, end) for disjoint ranges that cover [0, count) and returns when all are done. The ranges begin
  /// at multiples of `chunk_size` and never depend on the thread count, which keeps results independent of it.
  template <class Work>
  void parallel_for(i32 count, i32 chunk_size, Work &&work)
  {
    if (count <= 0) {
      return;
    }

    if (count > chunk_size * chunk_limit) {
      chunk_size = (count + chunk_limit - 1) / chunk_limit;
    }

    if (workers_.empty() || count <= chunk_size) {
      for (i32 begin = 0; begin < count; begin += chunk_size) {
        work(begin, begin + chunk_size < count ? begin + chunk_size : count);
      }
      return;
    }

    using Target = std::remove_reference_t<Work>;
    const Invoke invoke = [](void *target, i32 begin, i32 end) {
      (*static_cast<Target *>(target))(begin, end);
    };
    run(invoke, const_cast<void *>(static_cast<const void *>(std::addressof(work))), count, chunk_size);
  }

private:
  using Invoke = void (*)(void *target, i32 begin, i32 end);

  // Chunk numbers have to fit into 16 bits.
  static constexpr i32 chunk_limit = 0xFFFF;

  struct Loop {
    std::atomic<Invoke> invoke{nullptr};
    std::atomic<void *> target{nullptr};
    std::atomic<i32> count{0};
    std::atomic<i32> chunk_size{1};
    std::atomic<i32> threads{1};
  };

  // One per thread, on its own cache line, so threads that a loop does not need are not disturbed by it.
  struct alignas(64) Slot {
    // The chunks this thread still has to run: epoch << 32 | next << 16 | end. Claiming a chunk compares the epoch too,
    // so a late thread can never run part of a newer loop with the parameters of an older one.
    std::atomic<u64> range{0};
    // Epoch of the newest loop this thread was asked to join.
    std::atomic<u32> wake{0};
    std::atomic<u32> sleeping{0};
  };

  void run(Invoke invoke, void *target, i32 count, i32 chunk_size);
  void work_on(u32 epoch, i32 self);
  u32 wait_for_loop(Slot &slot, u32 last_epoch);
  void worker_main(i32 self);

  alignas(64) Loop loop_;
  alignas(64) std::atomic<i32> pending_chunks_{0};
  std::unique_ptr<Slot[]> slots_;
  u32 epoch_ = 0;
  std::atomic<bool> quit_{false};
  std::vector<std::thread> workers_;
};

} // namespace tumble
