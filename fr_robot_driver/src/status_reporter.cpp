#include "fr_robot_driver/status_reporter.hpp"

#include <ctime>
#include <iomanip>
#include <sstream>
#include <utility>

namespace fr_robot_driver
{
StatusReporter::StatusReporter(
  std::string component_name, std::string ip, bool has_gripper, int gripper_index)
: component_name_(std::move(component_name)),
  ip_(std::move(ip)),
  has_gripper_(has_gripper),
  gripper_index_(gripper_index)
{
}

std::string StatusReporter::formatUtc(std::chrono::system_clock::time_point tp)
{
  const std::time_t tt = std::chrono::system_clock::to_time_t(tp);
  std::tm utc_tm{};
  gmtime_r(&tt, &utc_tm);
  char buf[32];
  std::strftime(buf, sizeof(buf), "%Y-%m-%dT%H:%M:%SZ", &utc_tm);
  return std::string(buf);
}

bool StatusReporter::evaluate(
  const Input & in, diagnostic_msgs::msg::DiagnosticStatus & out_msg)
{
  using diagnostic_msgs::msg::DiagnosticStatus;
  using diagnostic_msgs::msg::KeyValue;

  const bool fresh = in.snap.link_up;
  int fault_class = 0;
  uint8_t level = DiagnosticStatus::OK;
  std::string message = "ok";

  if (!fresh) {
    if (!in.snap.ever_received && in.hw_state == HardwareState::Unconfigured) {
      fault_class = 0;
      level = DiagnosticStatus::WARN;
      message = "waiting for controller state stream";
    } else {
      fault_class = 3;
      level = DiagnosticStatus::ERROR;
      message = "link down (possible controller power off)";
    }
  } else {
    if (in.hw_state == HardwareState::Unconfigured || in.hw_state == HardwareState::Finalized) {
      fault_class = classifyRobotFault(in.snap.raw);
    } else {
      fault_class = classifyFault(in.snap, in.expected_link_loss_count, in.protective_stop != ProtectiveStop::None);
    }
    if (fault_class == 3) {
      level = DiagnosticStatus::ERROR;
      message = "link down (possible controller power off)";
    } else if (fault_class == 2) {
      level = DiagnosticStatus::ERROR;
      message = "emergency stop: " + describeRobotFault(in.snap.raw);
    } else if (fault_class == 1) {
      level = DiagnosticStatus::ERROR;
      std::string detail = describeRobotFault(in.snap.raw);
      if (in.protective_stop != ProtectiveStop::None) {
        if (!detail.empty()) {
          detail += ", ";
        }
        detail += std::string("protective_stop (") + toString(in.protective_stop) + ")";
      }
      message = "robot fault: " + detail;
    } else if (in.hw_state == HardwareState::Unconfigured) {
      level = DiagnosticStatus::WARN;
      message = "controller reachable, hardware unconfigured";
    }
  }
  if (!in.linked_estop.empty()) {
    // Next to this machine's own state, not instead of it
    const std::string linked = "linked emergency stop: " + in.linked_estop;
    message = message == "ok" ? linked : message + "; " + linked;
    level = DiagnosticStatus::ERROR;
  }

  const std::string now_utc_str = formatUtc(in.now_utc);
  const std::string state_key = std::to_string(level) + "|" + message;
  if (since_utc_.empty()) {
    since_utc_ = now_utc_str;
    current_state_key_ = state_key;
    if (level == DiagnosticStatus::ERROR) {
      in_error_ = true;
      active_error_msg_ = message;
      active_error_start_utc_ = now_utc_str;
    }
  } else if (state_key != current_state_key_) {
    if (in_error_) {
      previous_fault_ =
        active_error_msg_ + " (" + active_error_start_utc_ + " .. " + now_utc_str + ")";
      in_error_ = false;
    }
    if (level == DiagnosticStatus::ERROR) {
      in_error_ = true;
      active_error_msg_ = message;
      active_error_start_utc_ = now_utc_str;
    }
    current_state_key_ = state_key;
    since_utc_ = now_utc_str;
  }

  std::string servo_stream = "off";
  if (in.hw_state == HardwareState::Active) {
    servo_stream =
      (in.cmd_state == CommandWorker::State::Streaming) ? "streaming" : "paused";
  }

  const std::string arm_commands =
    in.gripper_busy ? "paused (gripper busy)" : "accepted";

  out_msg.level = level;
  out_msg.name = component_name_;
  out_msg.message = message;
  out_msg.hardware_id = ip_;
  out_msg.values.clear();

  auto add_kv = [&](const std::string & k, const std::string & v) {
    KeyValue kv;
    kv.key = k;
    kv.value = v;
    out_msg.values.push_back(std::move(kv));
  };

  // Keys strictly before servo_queue_len trigger immediate publication on change.
  add_kv("fault_class", std::to_string(fault_class));
  add_kv("main_code", fresh ? std::to_string(in.snap.raw.main_code) : "unknown");
  add_kv("sub_code", fresh ? std::to_string(in.snap.raw.sub_code) : "unknown");
  add_kv(
    "enabled",
    fresh ? (in.snap.raw.robot_enable_state == 1 ? "true" : "false") : "unknown");
  add_kv("estop", fresh ? (in.snap.raw.emergency_stop != 0 ? "true" : "false") : "unknown");
  add_kv("linked_estop", in.linked_estop.empty() ? "none" : in.linked_estop);
  add_kv(
    "safety_stop0", fresh ? (in.snap.raw.safety_stop0 != 0 ? "true" : "false") : "unknown");
  add_kv(
    "safety_stop1", fresh ? (in.snap.raw.safety_stop1 != 0 ? "true" : "false") : "unknown");
  add_kv("hardware_state", toString(in.hw_state));
  add_kv("link", fresh ? "up" : "down");
  add_kv("servo_stream", servo_stream);
  add_kv("arm_commands", arm_commands);

  if (has_gripper_) {
    add_kv(
      "gripper_active",
      fresh ? (isGripperActive(in.snap.raw, gripper_index_) ? "true" : "false") : "unknown");
    add_kv("gripper_fault", fresh ? std::to_string(in.snap.raw.gripper_fault) : "unknown");
    add_kv(
      "gripper_motion_done",
      fresh ? std::to_string(in.snap.raw.gripper_motion_done) : "unknown");
    add_kv("gripper_position_source", toString(in.snap.gripper_position_source));
    add_kv("gripper_busy", in.gripper_busy ? "true" : "false");
    add_kv("gripper_command_failures", std::to_string(in.gripper_command_failures));
  }

  const std::size_t pre_queue_count = out_msg.values.size();

  add_kv("servo_queue_len", fresh ? std::to_string(in.snap.raw.mc_queue_len) : "unknown");
  if (has_gripper_) {
    add_kv(
      "gripper_position",
      fresh ? std::to_string(in.snap.raw.gripper_position) : "unknown");
  }

  std::string age_str = "none";
  if (in.snap.ever_received) {
    const auto age_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
      in.now_steady - in.snap.frame_time).count();
    age_str = std::to_string(age_ms < 0 ? 0 : age_ms);
  }
  add_kv("last_frame_age_ms", age_str);
  add_kv("since", since_utc_);
  add_kv("previous", previous_fault_);

  bool changed = !has_published_ || level != prev_level_ || message != prev_message_ ||
    prev_pre_queue_values_.size() != pre_queue_count;
  if (!changed) {
    for (std::size_t i = 0; i < pre_queue_count; ++i) {
      if (out_msg.values[i].value != prev_pre_queue_values_[i]) {
        changed = true;
        break;
      }
    }
  }

  const bool periodic_due =
    !has_published_ || (in.now_steady - last_publish_time_) >= std::chrono::milliseconds(1000);

  if (!changed && !periodic_due) {
    return false;
  }

  has_published_ = true;
  prev_level_ = level;
  prev_message_ = message;
  prev_pre_queue_values_.resize(pre_queue_count);
  for (std::size_t i = 0; i < pre_queue_count; ++i) {
    prev_pre_queue_values_[i] = out_msg.values[i].value;
  }
  last_publish_time_ = in.now_steady;
  return true;
}

}  // namespace fr_robot_driver
