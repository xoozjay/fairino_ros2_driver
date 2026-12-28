// Dedicated TCP 8080 instant-command thread (handles STOP during Stopping).
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include "fr_client_library/instant_channel.hpp"

namespace fr_robot_driver
{
class InstantWorker
{
public:
  InstantWorker(std::string ip, uint16_t port = 8080);
  ~InstantWorker();

  InstantWorker(const InstantWorker &) = delete;
  InstantWorker & operator=(const InstantWorker &) = delete;

  void start();
  void requestStop();
  void join();

  bool connect(std::chrono::milliseconds timeout);
  void disconnect();
  fr_client_library::InstantStatus sendStop(std::chrono::milliseconds timeout);

private:
  enum class Op
  {
    None,
    Connect,
    Disconnect,
    Stop,
  };

  void run();

  fr_client_library::InstantChannel channel_;
  std::mutex mu_;
  std::condition_variable cv_req_;
  std::condition_variable cv_done_;
  bool stop_ = false;
  Op pending_op_ = Op::None;
  std::chrono::milliseconds op_timeout_{0};
  bool connect_result_ = false;
  fr_client_library::InstantStatus stop_result_ = fr_client_library::InstantStatus::Disconnected;
  std::thread thread_;
};

}  // namespace fr_robot_driver
