#include "fr_robot_driver/gripper_slot.hpp"

#include <utility>

namespace fr_robot_driver
{
GripperSlot::GoalHandlePtr GripperSlot::acceptNewGoal(
  GoalHandlePtr handle, int pos_pct, int force_pct)
{
  std::lock_guard<std::mutex> lock(mu_);
  GoalHandlePtr to_abort;
  if (pending_) {
    to_abort = std::move(pending_->handle);
    pending_.reset();
  } else if (inflight_ && !inflight_->terminated) {
    inflight_->terminated = true;
    to_abort = inflight_->handle;
  }

  Entry entry;
  entry.id = next_id_++;
  entry.handle = std::move(handle);
  entry.pos_pct = pos_pct;
  entry.force_pct = force_pct;
  pending_ = std::move(entry);
  return to_abort;
}

bool GripperSlot::requestCancel(const GoalHandlePtr & handle, double current_pos_m)
{
  std::lock_guard<std::mutex> lock(mu_);
  if (pending_ && pending_->handle == handle) {
    completed_.push_back(CompletedGoal{
      std::move(pending_->handle),
      GoalTerminalStatus::Canceled,
      false,
      false,
      current_pos_m,
    });
    pending_.reset();
    return true;
  }
  if (inflight_ && inflight_->handle == handle && !inflight_->terminated) {
    inflight_->terminated = true;
    completed_.push_back(CompletedGoal{
      inflight_->handle,
      GoalTerminalStatus::Canceled,
      false,
      false,
      current_pos_m,
    });
    return true;
  }
  return false;
}

bool GripperSlot::hasPending() const
{
  std::lock_guard<std::mutex> lock(mu_);
  return pending_.has_value();
}

bool GripperSlot::hasInflight() const
{
  std::lock_guard<std::mutex> lock(mu_);
  return inflight_.has_value();
}

std::optional<GripperSlot::PendingCmd> GripperSlot::takePendingToInflight()
{
  std::lock_guard<std::mutex> lock(mu_);
  if (!pending_) {
    return std::nullopt;
  }
  PendingCmd cmd{pending_->id, pending_->pos_pct, pending_->force_pct};
  inflight_ = std::move(pending_);
  pending_.reset();
  return cmd;
}

void GripperSlot::finishInflight(
  uint64_t id, GoalTerminalStatus status, bool reached_goal, bool stalled, double end_pos_m)
{
  std::lock_guard<std::mutex> lock(mu_);
  if (!inflight_ || inflight_->id != id) {
    return;
  }
  if (!inflight_->terminated) {
    const bool forced_abort = inflight_->abort_on_finish;
    completed_.push_back(CompletedGoal{
      std::move(inflight_->handle),
      forced_abort ? GoalTerminalStatus::Aborted : status,
      forced_abort ? false : reached_goal,
      forced_abort ? false : stalled,
      end_pos_m,
    });
  }
  inflight_.reset();
}

void GripperSlot::abortPendingAndFlagInflight(double current_pos_m)
{
  std::lock_guard<std::mutex> lock(mu_);
  if (pending_) {
    completed_.push_back(CompletedGoal{
      std::move(pending_->handle),
      GoalTerminalStatus::Aborted,
      false,
      false,
      current_pos_m,
    });
    pending_.reset();
  }
  if (inflight_ && !inflight_->terminated) {
    inflight_->abort_on_finish = true;
  }
}

void GripperSlot::abortAllImmediately(double current_pos_m)
{
  std::lock_guard<std::mutex> lock(mu_);
  if (pending_) {
    completed_.push_back(CompletedGoal{
      std::move(pending_->handle),
      GoalTerminalStatus::Aborted,
      false,
      false,
      current_pos_m,
    });
    pending_.reset();
  }
  if (inflight_) {
    if (!inflight_->terminated) {
      inflight_->terminated = true;
      completed_.push_back(CompletedGoal{
        std::move(inflight_->handle),
        GoalTerminalStatus::Aborted,
        false,
        false,
        current_pos_m,
      });
    }
    inflight_.reset();
  }
}

std::vector<GripperSlot::CompletedGoal> GripperSlot::drainCompleted()
{
  std::lock_guard<std::mutex> lock(mu_);
  std::vector<CompletedGoal> out;
  out.swap(completed_);
  return out;
}

GripperSlot::GoalHandlePtr GripperSlot::activeFeedbackHandle() const
{
  std::lock_guard<std::mutex> lock(mu_);
  if (inflight_ && !inflight_->terminated) {
    return inflight_->handle;
  }
  if (pending_) {
    return pending_->handle;
  }
  return nullptr;
}

}  // namespace fr_robot_driver
