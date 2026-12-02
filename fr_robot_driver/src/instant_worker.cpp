#include "fr_robot_driver/instant_worker.hpp"

#include <utility>

namespace fr_robot_driver
{
InstantWorker::InstantWorker(std::string ip, uint16_t port)
: channel_(std::move(ip), port)
{
}

InstantWorker::~InstantWorker()
{
  requestStop();
  join();
}

void InstantWorker::start()
{
  std::lock_guard<std::mutex> lock(mu_);
  if (!thread_.joinable()) {
    stop_ = false;
    thread_ = std::thread(&InstantWorker::run, this);
  }
}

void InstantWorker::requestStop()
{
  {
    std::lock_guard<std::mutex> lock(mu_);
    stop_ = true;
  }
  channel_.close();
  cv_req_.notify_all();
  cv_done_.notify_all();
}

void InstantWorker::join()
{
  if (thread_.joinable()) {
    thread_.join();
  }
}

bool InstantWorker::connect(std::chrono::milliseconds timeout)
{
  std::unique_lock<std::mutex> lock(mu_);
  if (stop_) {
    return false;
  }
  pending_op_ = Op::Connect;
  op_timeout_ = timeout;
  cv_req_.notify_one();
  cv_done_.wait(lock, [&]() { return stop_ || pending_op_ == Op::None; });
  return !stop_ && connect_result_;
}

void InstantWorker::disconnect()
{
  std::unique_lock<std::mutex> lock(mu_);
  if (stop_) {
    return;
  }
  pending_op_ = Op::Disconnect;
  cv_req_.notify_one();
  cv_done_.wait(lock, [&]() { return stop_ || pending_op_ == Op::None; });
}

fr_client_library::InstantStatus InstantWorker::sendStop(std::chrono::milliseconds timeout)
{
  std::unique_lock<std::mutex> lock(mu_);
  if (stop_) {
    return fr_client_library::InstantStatus::Disconnected;
  }
  pending_op_ = Op::Stop;
  op_timeout_ = timeout;
  cv_req_.notify_one();
  cv_done_.wait(lock, [&]() { return stop_ || pending_op_ == Op::None; });
  return stop_ ? fr_client_library::InstantStatus::Disconnected : stop_result_;
}

void InstantWorker::run()
{
  while (true) {
    Op op = Op::None;
    std::chrono::milliseconds timeout{0};
    {
      std::unique_lock<std::mutex> lock(mu_);
      cv_req_.wait(lock, [&]() { return stop_ || pending_op_ != Op::None; });
      if (stop_) {
        break;
      }
      op = pending_op_;
      timeout = op_timeout_;
    }

    bool conn_ok = false;
    auto stop_res = fr_client_library::InstantStatus::Disconnected;
    switch (op) {
      case Op::Connect:
        conn_ok = channel_.connect(timeout);
        break;
      case Op::Disconnect:
        channel_.close();
        break;
      case Op::Stop:
        stop_res = channel_.sendStop(timeout);
        break;
      case Op::None:
        break;
    }

    {
      std::lock_guard<std::mutex> lock(mu_);
      if (op == Op::Connect) {
        connect_result_ = conn_ok;
      } else if (op == Op::Stop) {
        stop_result_ = stop_res;
      }
      pending_op_ = Op::None;
    }
    cv_done_.notify_all();
  }

  channel_.close();
}

}  // namespace fr_robot_driver
