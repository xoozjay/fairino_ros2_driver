// Dedicated TCP 8080 instant-command thread. STOP goes out in parallel with whatever CommandWorker
// is waiting for on TCP 20003.
#pragma once

#include <semaphore.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include "fr_client_library/instant_channel.hpp"
#include "rclcpp/logger.hpp"

namespace fr_robot_driver
{
class InstantWorker
{
public:
  InstantWorker(
    std::string ip, uint16_t port, std::chrono::milliseconds timeout, int rt_priority,
    rclcpp::Logger logger);
  ~InstantWorker();

  InstantWorker(const InstantWorker &) = delete;
  InstantWorker & operator=(const InstantWorker &) = delete;

  void start();
  void requestStop();
  void join();

  // Connects unless already connected.
  bool connect();
  void disconnect();

  // RT-safe: has the thread send STOP at once and returns without waiting.
  void postStop();
  // Sends STOP after any posted one and waits for its reply. If the posted STOP failed (which
  // closes the connection), returns that failure.
  fr_client_library::InstantStatus sendStop();

private:
  enum class Op
  {
    None,
    Connect,
    Disconnect,
    Stop,
  };

  void run();
  void submitAndWait(std::unique_lock<std::mutex> & lock, Op op);

  fr_client_library::InstantChannel channel_;
  const std::chrono::milliseconds timeout_;
  const int rt_priority_;
  rclcpp::Logger logger_;
  sem_t wake_sem_{};
  std::atomic<bool> stop_posted_{false};
  std::mutex mu_;
  std::condition_variable cv_done_;
  bool stop_ = false;
  Op pending_op_ = Op::None;
  bool connect_result_ = false;
  fr_client_library::InstantStatus stop_result_ = fr_client_library::InstantStatus::Disconnected;
  std::thread thread_;
};

}  // namespace fr_robot_driver
