#include "fr_robot_driver/state_receiver.hpp"

#include <utility>

namespace fr_robot_driver
{
StateReceiver::StateReceiver(Options options, std::function<void()> on_update)
: opts_(std::move(options)),
  on_update_(std::move(on_update)),
  stream_(opts_.ip, opts_.port)
{
}

StateReceiver::~StateReceiver()
{
  requestStop();
  join();
}

void StateReceiver::start()
{
  if (!thread_.joinable()) {
    stop_.store(false, std::memory_order_release);
    thread_ = std::thread(&StateReceiver::run, this);
  }
}

void StateReceiver::requestStop()
{
  stop_.store(true, std::memory_order_release);
  stream_.close();
  sleep_cv_.notify_all();
}

void StateReceiver::join()
{
  if (thread_.joinable()) {
    thread_.join();
  }
}

StateSnapshot StateReceiver::readExec()
{
  std::lock_guard<std::mutex> lock(exec_mu_);
  return exec_buf_.read();
}

void StateReceiver::setMoveHint(int target_pct)
{
  if (target_pct >= 0) {
    move_seq_.fetch_add(1, std::memory_order_acq_rel);
  }
  active_move_target_pct_.store(target_pct, std::memory_order_release);
}

void StateReceiver::publishAll(const StateSnapshot & snap)
{
  rt_buf_.publish(snap);
  cmd_buf_.publish(snap);
  {
    std::lock_guard<std::mutex> lock(exec_mu_);
    exec_buf_.publish(snap);
  }
  if (on_update_) {
    on_update_();
  }
}

void StateReceiver::interruptibleSleep(std::chrono::milliseconds duration)
{
  std::unique_lock<std::mutex> lock(sleep_mu_);
  sleep_cv_.wait_for(lock, duration, [&]() {
    return stop_.load(std::memory_order_acquire);
  });
}

void StateReceiver::run()
{
  bool ever_received = false;
  std::chrono::steady_clock::time_point last_frame_time{};
  std::chrono::steady_clock::time_point last_link_lost_time{};

  const auto link_timeout = std::chrono::milliseconds(opts_.link_timeout_ms);
  const auto reconnect_interval = std::chrono::milliseconds(opts_.reconnect_interval_ms);
  const auto connect_timeout = std::chrono::milliseconds(1000);

  while (!stop_.load(std::memory_order_acquire)) {
    if (!stream_.connect(connect_timeout)) {
      if (stop_.load(std::memory_order_acquire)) {
        break;
      }
      interruptibleSleep(reconnect_interval);
      continue;
    }

    bool was_up = false;
    const auto connect_time = std::chrono::steady_clock::now();

    while (!stop_.load(std::memory_order_acquire)) {
      fr_client_library::RobotState raw{};
      const auto st = stream_.readNext(raw, link_timeout);
      if (stop_.load(std::memory_order_acquire)) {
        break;
      }

      const auto now = std::chrono::steady_clock::now();
      if (st == fr_client_library::StreamStatus::Ok) {
        was_up = true;
        ever_received = true;
        last_frame_time = now;

        StateSnapshot snap;
        snap.link_up = true;
        snap.ever_received = true;
        snap.frame_time = now;
        snap.link_lost_time = last_link_lost_time;
        snap.link_loss_count = link_loss_count_.load(std::memory_order_acquire);
        snap.raw = raw;

        if (opts_.has_gripper) {
          if (raw.gripper_motion_done == 0) {
            gripper_zero_seq_.fetch_add(1, std::memory_order_acq_rel);
          }
          const uint64_t mseq = move_seq_.load(std::memory_order_acquire);
          const int target = active_move_target_pct_.load(std::memory_order_acquire);
          const auto reading =
            opening_tracker_.update(raw, true, opts_.gripper_index, mseq, target);
          snap.gripper_opening_m = reading.opening_m;
          snap.gripper_position_source = reading.source;
        }
        publishAll(snap);
        continue;
      }

      if (was_up) {
        // Link was up and timed out or disconnected: publish link-down snapshot and count loss.
        const uint64_t losses = link_loss_count_.fetch_add(1, std::memory_order_acq_rel) + 1;
        last_link_lost_time = now;

        if (opts_.has_gripper) {
          opening_tracker_.update(fr_client_library::RobotState{}, false, opts_.gripper_index, 0, -1);
        }

        StateSnapshot snap;
        snap.link_up = false;
        snap.ever_received = ever_received;
        snap.frame_time = last_frame_time;
        snap.link_lost_time = last_link_lost_time;
        snap.link_loss_count = losses;
        snap.gripper_opening_m = kGripperMaxOpeningM;
        snap.gripper_position_source = GripperPositionSource::UnknownNotActive;
        publishAll(snap);
        break;
      }

      // Never received a frame on this connection yet.
      if (st == fr_client_library::StreamStatus::Disconnected ||
          (now - connect_time) >= std::chrono::milliseconds(2000))
      {
        break;
      }
    }

    stream_.close();
    if (!stop_.load(std::memory_order_acquire)) {
      interruptibleSleep(reconnect_interval);
    }
  }

  stream_.close();
}

}  // namespace fr_robot_driver
