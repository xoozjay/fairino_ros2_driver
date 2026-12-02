// Single-slot coordination between the gripper action server and CommandWorker.
#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <vector>

#include "control_msgs/action/parallel_gripper_command.hpp"
#include "rclcpp_action/server_goal_handle.hpp"

namespace fr_robot_driver
{
class GripperSlot
{
public:
  using Action = control_msgs::action::ParallelGripperCommand;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
  using GoalHandlePtr = std::shared_ptr<GoalHandle>;

  enum class GoalTerminalStatus
  {
    Succeeded,
    Aborted,
    Canceled,
  };

  struct PendingCmd
  {
    uint64_t id = 0;
    int pos_pct = 0;
    int force_pct = 20;
  };

  struct CompletedGoal
  {
    GoalHandlePtr handle;
    GoalTerminalStatus status = GoalTerminalStatus::Aborted;
    bool reached_goal = false;
    bool stalled = false;
    double position_m = 0.0;
  };

  // Installs a new pending goal. Returns the previous goal handle (pending or
  // in-flight) to be aborted immediately by the caller outside the mutex.
  GoalHandlePtr acceptNewGoal(GoalHandlePtr handle, int pos_pct, int force_pct);

  // Handles an incoming cancel request. Queues Canceled completion for the
  // 20 ms timer (never calls goal_handle->canceled() inside handle_cancel).
  bool requestCancel(const GoalHandlePtr & handle, double current_pos_m);

  bool hasPending() const;
  bool hasInflight() const;

  // Moves pending -> inflight for CommandWorker execution.
  std::optional<PendingCmd> takePendingToInflight();

  // Marks in-flight command finished with controller outcome.
  void finishInflight(
    uint64_t id, GoalTerminalStatus status, bool reached_goal, bool stalled, double end_pos_m);

  // Aborts any unstarted pending goal and flags any in-flight goal to finish as Aborted.
  void abortPendingAndFlagInflight(double current_pos_m);

  // Aborts both pending and in-flight goals immediately (e.g. link loss / shutdown).
  void abortAllImmediately(double current_pos_m);

  // Called by the 20 ms executor timer.
  std::vector<CompletedGoal> drainCompleted();
  GoalHandlePtr activeFeedbackHandle() const;

private:
  struct Entry
  {
    uint64_t id = 0;
    GoalHandlePtr handle;
    int pos_pct = 0;
    int force_pct = 20;
    bool terminated = false;
    bool abort_on_finish = false;
  };

  mutable std::mutex mu_;
  uint64_t next_id_ = 1;
  std::optional<Entry> pending_;
  std::optional<Entry> inflight_;
  std::vector<CompletedGoal> completed_;
};

}  // namespace fr_robot_driver
