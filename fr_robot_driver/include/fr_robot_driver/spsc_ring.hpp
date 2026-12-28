// Lock-free single-producer, single-consumer ring buffer with power-of-two capacity.
#pragma once

#include <array>
#include <atomic>
#include <cstddef>

namespace fr_robot_driver
{
template<typename T, std::size_t Capacity>
class SpscRing
{
  static_assert(
    Capacity > 0 && (Capacity & (Capacity - 1)) == 0,
    "SpscRing Capacity must be a positive power of two");

public:
  // Producer only. Returns false if full.
  bool push(const T & item)
  {
    const std::size_t tail = tail_.load(std::memory_order_relaxed);
    const std::size_t head = head_.load(std::memory_order_acquire);
    if (tail - head >= Capacity) {
      return false;
    }
    buf_[tail & kMask] = item;
    tail_.store(tail + 1, std::memory_order_release);
    return true;
  }

  // Consumer only. Returns false if empty.
  bool pop(T & item)
  {
    const std::size_t head = head_.load(std::memory_order_relaxed);
    const std::size_t tail = tail_.load(std::memory_order_acquire);
    if (head == tail) {
      return false;
    }
    item = buf_[head & kMask];
    head_.store(head + 1, std::memory_order_release);
    return true;
  }

  // Consumer only. Discards all queued elements.
  void clear()
  {
    const std::size_t tail = tail_.load(std::memory_order_acquire);
    head_.store(tail, std::memory_order_release);
  }

  bool empty() const
  {
    return head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_acquire);
  }

  std::size_t size() const
  {
    const std::size_t tail = tail_.load(std::memory_order_acquire);
    const std::size_t head = head_.load(std::memory_order_acquire);
    return tail - head;
  }

  static constexpr std::size_t capacity() { return Capacity; }

private:
  static constexpr std::size_t kMask = Capacity - 1;

  alignas(64) std::atomic<std::size_t> head_{0};
  alignas(64) std::atomic<std::size_t> tail_{0};
  std::array<T, Capacity> buf_{};
};

}  // namespace fr_robot_driver
