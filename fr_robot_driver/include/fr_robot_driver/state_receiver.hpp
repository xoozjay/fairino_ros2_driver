// Dedicated TCP 20004 state-frame receiver thread and three-reader triple buffers.
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

#include "fr_client_library/state_stream.hpp"
#include "fr_robot_driver/state_snapshot.hpp"
#include "fr_robot_driver/triple_buffer.hpp"

namespace fr_robot_driver
{
class StateReceiver
{
public:
  struct Options
  {
    std::string ip;
    uint16_t port = 20004;
    int reconnect_interval_ms = 2000;
    bool has_gripper = false;
    int gripper_index = 1;
  };

  StateReceiver(Options options, std::function<void()> on_update);
  ~StateReceiver();

  StateReceiver(const StateReceiver &) = delete;
  StateReceiver & operator=(const StateReceiver &) = delete;

  void start();
  void requestStop();
  void join();

  // Real-time thread reader (single reader, lock-free).
  const StateSnapshot & readRt() { return rt_buf_.read(); }

  // CommandWorker thread reader (single reader, lock-free).
  const StateSnapshot & readCmd() { return cmd_buf_.read(); }

  // Executor threads reader (multiple callback groups may call concurrently).
  StateSnapshot readExec();

  uint64_t linkLossCount() const
  {
    return link_loss_count_.load(std::memory_order_acquire);
  }

  uint64_t gripperZeroSeq() const
  {
    return gripper_zero_seq_.load(std::memory_order_acquire);
  }

  // Called by CommandWorker when starting/ending a MoveGripper command so the
  // opening tracker knows whether a 0% frame precedes the first non-zero reading.
  void setMoveHint(int target_pct);

  // Link-loss timeout: max(3 x push period, 100 ms); 100 ms until configure reads the period.
  void setLinkTimeout(std::chrono::milliseconds timeout)
  {
    link_timeout_ms_.store(static_cast<int>(timeout.count()), std::memory_order_release);
  }

private:
  void run();
  void publishAll(const StateSnapshot & snap);
  void interruptibleSleep(std::chrono::milliseconds duration);

  Options opts_;
  std::function<void()> on_update_;
  fr_client_library::StateStream stream_;

  TripleBuffer<StateSnapshot> rt_buf_;
  TripleBuffer<StateSnapshot> cmd_buf_;
  std::mutex exec_mu_;
  TripleBuffer<StateSnapshot> exec_buf_;

  GripperOpeningTracker opening_tracker_;
  std::atomic<uint64_t> link_loss_count_{0};
  std::atomic<int> link_timeout_ms_{100};
  std::atomic<uint64_t> gripper_zero_seq_{0};
  std::atomic<uint64_t> move_seq_{0};
  std::atomic<int> active_move_target_pct_{-1};

  std::mutex sleep_mu_;
  std::condition_variable sleep_cv_;
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

}  // namespace fr_robot_driver
