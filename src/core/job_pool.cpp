#include "core/job_pool.hpp"
#include <algorithm>

#if defined(_M_X64) || defined(__x86_64__)
#include <immintrin.h>
#endif

namespace tumble {
namespace {

constexpr i32 thread_limit = 256;
constexpr i32 spins_before_sleep = 4000;

void pause()
{
#if defined(_M_X64) || defined(__x86_64__)
  _mm_pause();
#else
  std::this_thread::yield();
#endif
}

} // namespace

JobPool::JobPool(i32 threads)
{
  threads = std::clamp(threads, 1, thread_limit);
  if (threads == 1) {
    return;
  }

  // Slots can't be moved, which assigning would require.
  Array<Slot>(std::size_t(threads)).swap(slots_);
  workers_.reserve(std::size_t(threads - 1));
  for (i32 i = 1; i < threads; i++) {
    workers_.emplace_back([this, i] {
      worker_main(i);
    });
  }
}

JobPool::~JobPool()
{
  quit_.store(true, std::memory_order_seq_cst);
  epoch_++;
  for (std::size_t i = 1; i <= workers_.size(); i++) {
    slots_[i].wake.store(epoch_, std::memory_order_seq_cst);
    slots_[i].wake.notify_one();
  }

  for (std::thread &worker : workers_) {
    worker.join();
  }
}

void JobPool::run(Invoke invoke, void *target, i32 count, i32 chunk_size)
{
  const i32 chunks = (count + chunk_size - 1) / chunk_size;
  const i32 threads = std::min(chunks, thread_count());
  const u32 epoch = ++epoch_;

  loop_.invoke.store(invoke, std::memory_order_release);
  loop_.target.store(target, std::memory_order_release);
  loop_.count.store(count, std::memory_order_release);
  loop_.chunk_size.store(chunk_size, std::memory_order_release);
  loop_.threads.store(threads, std::memory_order_release);
  pending_chunks_.store(chunks, std::memory_order_release);

  for (i32 i = 0; i < threads; i++) {
    const u64 begin = u64(chunks) * u64(i) / u64(threads);
    const u64 end = u64(chunks) * u64(i + 1) / u64(threads);
    slots_[i].range.store(u64(epoch) << 32 | begin << 16 | end, std::memory_order_release);
  }

  for (i32 i = 1; i < threads; i++) {
    Slot &slot = slots_[i];
    slot.wake.store(epoch, std::memory_order_seq_cst);
    if (slot.sleeping.load(std::memory_order_seq_cst)) {
      slot.wake.notify_one();
    }
  }

  work_on(epoch, 0);
  while (pending_chunks_.load(std::memory_order_acquire) != 0) {
    pause();
  }
}

void JobPool::work_on(u32 epoch, i32 self)
{
  // These may already belong to a newer loop, but then no range carries `epoch` any more and every claim below fails.
  // The acquire loads pair with the release stores in run().
  const Invoke invoke = loop_.invoke.load(std::memory_order_acquire);
  void *const target = loop_.target.load(std::memory_order_acquire);
  const i32 count = loop_.count.load(std::memory_order_acquire);
  const i32 chunk_size = loop_.chunk_size.load(std::memory_order_acquire);
  const i32 threads = loop_.threads.load(std::memory_order_acquire);

  i32 finished = 0;
  i32 owner = self;
  for (i32 visited = 0; visited < threads; visited++) {
    std::atomic<u64> &range = slots_[owner].range;
    u64 current = range.load(std::memory_order_acquire);
    while (u32(current >> 32) == epoch) {
      const i32 next = i32(current >> 16 & 0xFFFF);
      const i32 end = i32(current & 0xFFFF);
      if (next >= end) {
        break;
      }

      // The owner runs front to back, helpers take from the back.
      const bool is_owner = visited == 0;
      const u64 claimed = is_owner ? current + 0x10000 : current - 1;
      if (!range.compare_exchange_weak(current, claimed, std::memory_order_acq_rel, std::memory_order_acquire)) {
        continue;
      }

      const i32 begin = (is_owner ? next : end - 1) * chunk_size;
      invoke(target, begin, std::min(begin + chunk_size, count));
      finished++;
      current = range.load(std::memory_order_acquire);
    }
    owner = owner + 1 >= threads ? 0 : owner + 1;
  }

  if (finished > 0) {
    pending_chunks_.fetch_sub(finished, std::memory_order_acq_rel);
  }
}

// Returns the epoch of the newest loop, which equals `last_epoch` after a spurious wake-up.
u32 JobPool::wait_for_loop(Slot &slot, u32 last_epoch)
{
  // Spin for a while: inside a step the next loop is usually only microseconds away.
  u32 epoch = slot.wake.load(std::memory_order_acquire);
  for (i32 spin = 0; epoch == last_epoch && spin < spins_before_sleep; spin++) {
    pause();
    epoch = slot.wake.load(std::memory_order_acquire);
  }

  if (epoch != last_epoch) {
    return epoch;
  }

  slot.sleeping.store(1, std::memory_order_seq_cst);
  slot.wake.wait(last_epoch, std::memory_order_seq_cst);
  slot.sleeping.store(0, std::memory_order_seq_cst);
  return slot.wake.load(std::memory_order_acquire);
}

void JobPool::worker_main(i32 self)
{
  Slot &slot = slots_[self];
  u32 last_epoch = 0;
  while (true) {
    const u32 epoch = wait_for_loop(slot, last_epoch);
    if (quit_.load(std::memory_order_acquire)) {
      return;
    }

    if (epoch != last_epoch) {
      last_epoch = epoch;
      work_on(epoch, self);
    }
  }
}

} // namespace tumble
