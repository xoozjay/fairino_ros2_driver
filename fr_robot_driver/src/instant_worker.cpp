#include "fr_robot_driver/instant_worker.hpp"

#include <cerrno>
#include <utility>

#include "fr_robot_driver/thread_priority.hpp"

namespace fr_robot_driver
{
InstantWorker::InstantWorker(
  std::string ip, uint16_t port, std::chrono::milliseconds timeout, int rt_priority,
  rclcpp::Logger logger)
: channel_(std::move(ip), port),
  timeout_(timeout),
  rt_priority_(rt_priority),
  logger_(std::move(logger))
{
  sem_init(&wake_sem_, 0, 0);
}

InstantWorker::~InstantWorker()
{
  requestStop();
  join();
  sem_destroy(&wake_sem_);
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
  sem_post(&wake_sem_);
  cv_done_.notify_all();
}

void InstantWorker::join()
{
  if (thread_.joinable()) {
    thread_.join();
  }
}

void InstantWorker::submitAndWait(std::unique_lock<std::mutex> & lock, Op op)
{
  pending_op_ = op;
  sem_post(&wake_sem_);
  cv_done_.wait(lock, [&]() { return stop_ || pending_op_ == Op::None; });
}

void InstantWorker::postStop()
{
  stop_posted_.store(true, std::memory_order_release);
  sem_post(&wake_sem_);
}

bool InstantWorker::connect()
{
  std::unique_lock<std::mutex> lock(mu_);
  if (stop_) {
    return false;
  }
  submitAndWait(lock, Op::Connect);
  return !stop_ && connect_result_;
}

void InstantWorker::disconnect()
{
  std::unique_lock<std::mutex> lock(mu_);
  if (stop_) {
    return;
  }
  submitAndWait(lock, Op::Disconnect);
}

fr_client_library::InstantStatus InstantWorker::sendStop()
{
  std::unique_lock<std::mutex> lock(mu_);
  if (stop_) {
    return fr_client_library::InstantStatus::Disconnected;
  }
  submitAndWait(lock, Op::Stop);
  return stop_ ? fr_client_library::InstantStatus::Disconnected : stop_result_;
}

void InstantWorker::run()
{
  // A STOP must not wait for the CPU behind the ServoJ stream it stops.
  setFifoPriority(rt_priority_, logger_, "InstantWorker");

  auto posted_result = fr_client_library::InstantStatus::Ok;
  while (true) {
    while (sem_wait(&wake_sem_) != 0 && errno == EINTR) {}

    if (stop_posted_.exchange(false, std::memory_order_acq_rel)) {
      posted_result = channel_.sendStop(timeout_);
    }

    Op op = Op::None;
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (stop_) {
        break;
      }
      op = pending_op_;
    }
    if (op == Op::None) {
      continue;
    }

    bool conn_ok = false;
    auto stop_res = fr_client_library::InstantStatus::Disconnected;
    switch (op) {
      case Op::Connect:
        conn_ok = channel_.connected() || channel_.connect(timeout_);
        break;
      case Op::Disconnect:
        channel_.close();
        break;
      case Op::Stop:
        stop_res = posted_result == fr_client_library::InstantStatus::Ok ?
          channel_.sendStop(timeout_) : posted_result;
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
    posted_result = fr_client_library::InstantStatus::Ok;
    cv_done_.notify_all();
  }

  channel_.close();
}

}  // namespace fr_robot_driver
