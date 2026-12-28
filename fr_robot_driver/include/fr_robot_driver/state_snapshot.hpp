// State snapshot, fault classification, and gripper opening tracking.
#pragma once

#include <chrono>
#include <cstdint>
#include <string>

#include "fr_client_library/robot_state.hpp"

namespace fr_robot_driver
{
inline constexpr double kGripperMaxOpeningM = 0.04;

enum class HardwareState : uint8_t
{
  Unconfigured = 0,
  Inactive,
  Active,
  Finalized,
};

const char * toString(HardwareState s);

enum class GripperPositionSource : uint8_t
{
  Frame = 0,
  HeldDuringMotion,
  InferredOpenAfterActivation,
  UnknownNotActive,
};

const char * toString(GripperPositionSource s);

enum class ProtectiveStop : uint8_t
{
  None = 0,
  ArmMovedDuringGripper,
  PointQueueFull,
};

const char * toString(ProtectiveStop s);

struct StateSnapshot
{
  bool link_up = false;
  bool ever_received = false;
  std::chrono::steady_clock::time_point frame_time{};
  std::chrono::steady_clock::time_point link_lost_time{};
  uint64_t link_loss_count = 0;
  fr_client_library::RobotState raw{};
  double gripper_opening_m = kGripperMaxOpeningM;
  GripperPositionSource gripper_position_source = GripperPositionSource::UnknownNotActive;
};

bool isGripperActive(const fr_client_library::RobotState & raw, int gripper_index);

// Returns 2 (estop), 1 (robot fault), or 0 (ok).
int classifyRobotFault(const fr_client_library::RobotState & raw);

// Returns 3 (link down/lost), 2 (estop), 1 (robot fault or protective stop), or 0 (ok).
int classifyFault(
  const StateSnapshot & snap, uint64_t expected_link_loss_count, bool protective_stop);

// Formats active robot fault reasons for logs and ~/status. Empty if no fault.
std::string describeRobotFault(const fr_client_library::RobotState & raw);

// Tracks gripper opening across sparse 0%-feedback windows (StateReceiver thread only).
class GripperOpeningTracker
{
public:
  struct Reading
  {
    double opening_m = kGripperMaxOpeningM;
    GripperPositionSource source = GripperPositionSource::UnknownNotActive;
  };

  Reading update(
    const fr_client_library::RobotState & raw, bool link_up, int gripper_index,
    uint64_t move_seq, int active_move_target_pct);

private:
  bool has_known_ = false;
  double last_known_m_ = kGripperMaxOpeningM;
  uint64_t last_move_seq_ = 0;
  bool seen_zero_pos_since_move_ = false;
  bool seen_nonzero_after_zero_ = false;
};

}  // namespace fr_robot_driver
