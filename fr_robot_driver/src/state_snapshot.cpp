#include "fr_robot_driver/state_snapshot.hpp"

#include <algorithm>
#include <sstream>

namespace fr_robot_driver
{
const char * toString(HardwareState s)
{
  switch (s) {
    case HardwareState::Unconfigured: return "unconfigured";
    case HardwareState::Inactive:     return "inactive";
    case HardwareState::Active:       return "active";
    case HardwareState::Finalized:    return "finalized";
  }
  return "unconfigured";
}

const char * toString(GripperPositionSource s)
{
  switch (s) {
    case GripperPositionSource::Frame:                       return "frame";
    case GripperPositionSource::HeldDuringMotion:            return "held_during_motion";
    case GripperPositionSource::InferredOpenAfterActivation: return "inferred_open_after_activation";
    case GripperPositionSource::UnknownNotActive:            return "unknown_not_active";
  }
  return "unknown_not_active";
}

const char * toString(ProtectiveStop s)
{
  switch (s) {
    case ProtectiveStop::None:                  return "none";
    case ProtectiveStop::ArmMovedDuringGripper: return "arm command changed while gripper busy";
    case ProtectiveStop::PointQueueFull:        return "point queue full, ServoJ too slow";
  }
  return "none";
}

bool isGripperActive(const fr_client_library::RobotState & raw, int gripper_index)
{
  if (gripper_index < 1 || gripper_index > 16) {
    return false;
  }
  return (raw.gripper_active & static_cast<uint16_t>(1u << (gripper_index - 1))) != 0;
}

int classifyRobotFault(const fr_client_library::RobotState & raw)
{
  if (raw.emergency_stop != 0) {
    return 2;
  }
  if (raw.main_code != 0 || raw.collision_state != 0 ||
      raw.safety_stop0 != 0 || raw.safety_stop1 != 0 ||
      raw.robot_enable_state != 1 || raw.robot_state == 4)
  {
    return 1;
  }
  return 0;
}

int classifyFault(
  const StateSnapshot & snap, uint64_t expected_link_loss_count, bool protective_stop)
{
  if (!snap.link_up || snap.link_loss_count != expected_link_loss_count) {
    return 3;
  }
  const int robot_fault = classifyRobotFault(snap.raw);
  if (robot_fault == 2) {
    return 2;
  }
  if (robot_fault == 1 || protective_stop) {
    return 1;
  }
  return 0;
}

std::string describeRobotFault(const fr_client_library::RobotState & raw)
{
  std::ostringstream oss;
  auto append = [&](const std::string & part) {
    if (oss.tellp() > 0) {
      oss << ", ";
    }
    oss << part;
  };
  if (raw.emergency_stop != 0) {
    append("estop");
  }
  if (raw.main_code != 0) {
    append("main_code=" + std::to_string(raw.main_code) +
           " sub_code=" + std::to_string(raw.sub_code));
  }
  if (raw.collision_state != 0) {
    append("collision");
  }
  if (raw.safety_stop0 != 0) {
    append("safety_stop0");
  }
  if (raw.safety_stop1 != 0) {
    append("safety_stop1");
  }
  if (raw.robot_enable_state != 1) {
    append("disabled");
  }
  if (raw.robot_state == 4) {
    append("drag_teaching");
  }
  return oss.str();
}

GripperOpeningTracker::Reading GripperOpeningTracker::update(
  const fr_client_library::RobotState & raw, bool link_up, int gripper_index,
  uint64_t move_seq, int active_move_target_pct)
{
  if (move_seq != last_move_seq_) {
    last_move_seq_ = move_seq;
    seen_zero_pos_since_move_ = false;
    seen_nonzero_after_zero_ = false;
  }

  if (!link_up || !isGripperActive(raw, gripper_index)) {
    has_known_ = false;
    seen_zero_pos_since_move_ = false;
    seen_nonzero_after_zero_ = false;
    return {kGripperMaxOpeningM, GripperPositionSource::UnknownNotActive};
  }

  if (active_move_target_pct > 0) {
    if (raw.gripper_position == 0) {
      seen_zero_pos_since_move_ = true;
    } else if (seen_zero_pos_since_move_) {
      seen_nonzero_after_zero_ = true;
    }
  }

  const bool blind_zero = (raw.gripper_position == 0 && raw.gripper_motion_done == 0);
  const bool awaiting_nonzero =
    (active_move_target_pct > 0) && !seen_nonzero_after_zero_ && (raw.gripper_position == 0);

  if (blind_zero || awaiting_nonzero) {
    if (has_known_) {
      return {last_known_m_, GripperPositionSource::HeldDuringMotion};
    }
    return {kGripperMaxOpeningM, GripperPositionSource::InferredOpenAfterActivation};
  }

  const double pct = std::clamp(static_cast<double>(raw.gripper_position), 0.0, 100.0);
  last_known_m_ = (pct / 100.0) * kGripperMaxOpeningM;
  has_known_ = true;
  return {last_known_m_, GripperPositionSource::Frame};
}

}  // namespace fr_robot_driver
