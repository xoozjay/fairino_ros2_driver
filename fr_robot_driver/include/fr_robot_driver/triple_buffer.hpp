// Lock-free single-writer, single-reader triple buffer.
#pragma once

#include <array>
#include <atomic>
#include <cstdint>

namespace fr_robot_driver
{
template<typename T>
class TripleBuffer
{
public:
  TripleBuffer() = default;

  explicit TripleBuffer(const T & initial)
  : slots_{initial, initial, initial}
  {
  }

  // Called only by the writer thread.
  void publish(const T & value)
  {
    slots_[writer_idx_] = value;
    const uint8_t prev = middle_.exchange(
      static_cast<uint8_t>(writer_idx_ | kFreshBit), std::memory_order_acq_rel);
    writer_idx_ = prev & kIdxMask;
  }

  // Called only by the reader thread; reference stays valid until next read().
  const T & read()
  {
    const uint8_t cur = middle_.load(std::memory_order_relaxed);
    if ((cur & kFreshBit) != 0) {
      const uint8_t prev = middle_.exchange(reader_idx_, std::memory_order_acq_rel);
      reader_idx_ = prev & kIdxMask;
    }
    return slots_[reader_idx_];
  }

private:
  static constexpr uint8_t kFreshBit = 0x80;
  static constexpr uint8_t kIdxMask = 0x03;

  std::array<T, 3> slots_{};
  uint8_t writer_idx_ = 0;
  uint8_t reader_idx_ = 1;
  std::atomic<uint8_t> middle_{2};
};

}  // namespace fr_robot_driver
