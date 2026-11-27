// Wait-free "latest value" handoff between exactly one producer thread and exactly one
// consumer thread.
//
// Why a triple buffer and not a queue: the control loop only ever wants the NEWEST chunk.
// Old chunks are useless once a newer one exists, so there is nothing to queue. With three
// slots, the producer always has a slot to write into and the consumer always has a slot to
// read from, and neither ever waits for the other: both operations are a single atomic
// exchange. That is a stronger property than lock-free (it is wait-free), which is what you
// want on the real-time side.
//
// Slots: one owned by the producer ("back"), one owned by the consumer ("front"), and one in
// the middle that they swap through. The middle index is packed with a "fresh" bit so the
// consumer can tell whether the producer has published something since its last read.
#pragma once

#include <atomic>
#include <cstdint>
#include <type_traits>

namespace chunk_core {

template <typename T>
class TripleBuffer {
  static_assert(std::is_trivially_copyable_v<T>, "T must be trivially copyable");

 public:
  TripleBuffer() = default;
  TripleBuffer(const TripleBuffer&) = delete;
  TripleBuffer& operator=(const TripleBuffer&) = delete;

  // ---- Producer side (non-real-time thread) ----

  // The slot the producer may write into. Only valid until the next publish().
  T& write_slot() noexcept { return slots_[back_]; }

  // Make the contents of write_slot() visible to the consumer.
  void publish() noexcept {
    // release: everything written into slots_[back_] happens-before a consumer that
    // acquires this value. acquire: we may get back the slot the consumer just released,
    // and we must see its reads as finished before we overwrite it.
    const std::uint8_t prev =
        middle_.exchange(static_cast<std::uint8_t>(back_ | kFresh), std::memory_order_acq_rel);
    back_ = prev & kIndexMask;
  }

  // ---- Consumer side (real-time thread) ----

  // If a new value was published since the last call, swap it in and return true.
  // Wait-free: one load, at most one exchange, no loops.
  bool update() noexcept {
    if ((middle_.load(std::memory_order_relaxed) & kFresh) == 0) {
      return false;
    }
    const std::uint8_t prev = middle_.exchange(front_, std::memory_order_acq_rel);
    front_ = prev & kIndexMask;
    return true;
  }

  // The most recent value obtained by update().
  const T& read() const noexcept { return slots_[front_]; }

  static constexpr bool is_always_lock_free = std::atomic<std::uint8_t>::is_always_lock_free;

 private:
  static constexpr std::uint8_t kFresh = 0x4;
  static constexpr std::uint8_t kIndexMask = 0x3;

  T slots_[3]{};
  // Each side's index is touched by one thread only, so it needs no atomics.
  // alignas keeps the shared atomic off the cache lines the two sides write (avoids
  // false sharing).
  alignas(64) std::uint8_t back_ = 0;
  alignas(64) std::uint8_t front_ = 1;
  alignas(64) std::atomic<std::uint8_t> middle_{2};
};

static_assert(std::atomic<std::uint8_t>::is_always_lock_free);

}  // namespace chunk_core
