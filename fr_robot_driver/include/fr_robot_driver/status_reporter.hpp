// Formats and rate-limits ~/status (diagnostic_msgs/DiagnosticStatus) publishing.
#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "fr_robot_driver/command_worker.hpp"
#include "fr_robot_driver/state_snapshot.hpp"

namespace fr_robot_driver
{
class StatusReporter
{
public:
  StatusReporter(
    std::string component_name, std::string ip, bool has_gripper, int gripper_index);

  struct Input
  {
    StateSnapshot snap;
    HardwareState hw_state = HardwareState::Unconfigured;
    CommandWorker::State cmd_state = CommandWorker::State::Offline;
    bool gripper_busy = false;
    ProtectiveStop protective_stop = ProtectiveStop::None;
    std::string linked_estop;  // peers in an emergency, empty = none
    uint64_t expected_link_loss_count = 0;
    uint64_t gripper_command_failures = 0;
    std::chrono::steady_clock::time_point now_steady{};
    std::chrono::system_clock::time_point now_utc{};
  };

  // Builds a DiagnosticStatus message and returns true if it should be published
  // now (immediate on level/message/pre-queue key change, otherwise 1 Hz).
  bool evaluate(const Input & in, diagnostic_msgs::msg::DiagnosticStatus & out_msg);

private:
  static std::string formatUtc(std::chrono::system_clock::time_point tp);

  std::string component_name_;
  std::string ip_;
  bool has_gripper_;
  int gripper_index_;

  bool has_published_ = false;
  uint8_t prev_level_ = 0;
  std::string prev_message_;
  std::vector<std::string> prev_pre_queue_values_;
  std::chrono::steady_clock::time_point last_publish_time_{};

  std::string current_state_key_;
  std::string since_utc_;
  bool in_error_ = false;
  std::string active_error_msg_;
  std::string active_error_start_utc_;
  std::string previous_fault_{"none"};
};

}  // namespace fr_robot_driver
