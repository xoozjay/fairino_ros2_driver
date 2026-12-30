// Helper to construct minimal valid Fairino URDF XML + FakeController states for tests.
#pragma once

#include <chrono>
#include <sstream>
#include <string>
#include <thread>

#include "fr_client_library/robot_state_raw.hpp"
#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/hardware_info.hpp"

namespace fr_robot_driver::test_support
{
struct UrdfOptions
{
  std::string tf_prefix;
  std::string ns;
  std::string emergency_peers;
  uint16_t state_port = 20004;
  uint16_t rpc_port = 20003;
  uint16_t instant_port = 8080;
  int cmd_t_ms = 8;
  int update_rate_hz = 125;
  bool pause_when_idle = true;
  bool allow_unverified_version = false;
  std::string model = "fairino5_v6";
  bool allow_unknown_model = false;
  bool fk_check = true;
  double fk_pos_tol_mm = 10.0;
  double fk_ang_tol_deg = 1.0;
  bool has_gripper = false;
  int gripper_index = 1;
  int reconnect_interval_ms = 80;
  int configure_first_frame_ms = 2000;
  int servoj_timeout_ms = 100;
  int rpc_timeout_ms = 1000;
  int stop_timeout_ms = 1000;
  int cmd_t_cooldown_ms = 200;
  int gripper_stable_ms = 80;
  int move_gripper_timeout_ms = 3000;
  int act_gripper_timeout_ms = 1000;
};

template<typename Pred>
inline bool waitUntil(
  Pred && pred,
  std::chrono::milliseconds timeout = std::chrono::milliseconds(3000),
  std::chrono::milliseconds poll = std::chrono::milliseconds(2))
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!pred()) {
    if (std::chrono::steady_clock::now() >= deadline) {
      return false;
    }
    std::this_thread::sleep_for(poll);
  }
  return true;
}

inline std::string makeFairino5Urdf(const UrdfOptions & opt)
{
  const auto & p = opt.tf_prefix;
  std::ostringstream os;
  os << R"(<?xml version="1.0"?>
<robot name="fr_robot">
  <link name=")" << p << R"(base_link"/>
  <link name=")" << p << R"(shoulder_link"/>
  <link name=")" << p << R"(upper_arm_link"/>
  <link name=")" << p << R"(forearm_link"/>
  <link name=")" << p << R"(wrist_1_link"/>
  <link name=")" << p << R"(wrist_2_link"/>
  <link name=")" << p << R"(wrist_3_link"/>
  <link name=")" << p << R"(flange"/>

  <joint name=")" << p << R"(shoulder_pan_joint" type="revolute">
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <parent link=")" << p << R"(base_link"/>
    <child link=")" << p << R"(shoulder_link"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.05" upper="3.05" effort="150" velocity="3.14"/>
  </joint>
  <joint name=")" << p << R"(shoulder_lift_joint" type="revolute">
    <origin xyz="0 0 0.152" rpy="1.5708 0 0"/>
    <parent link=")" << p << R"(shoulder_link"/>
    <child link=")" << p << R"(upper_arm_link"/>
    <axis xyz="0 0 1"/>
    <limit lower="-4.62" upper="1.48" effort="150" velocity="3.14"/>
  </joint>
  <joint name=")" << p << R"(elbow_joint" type="revolute">
    <origin xyz="-0.425 0 0" rpy="0 0 0"/>
    <parent link=")" << p << R"(upper_arm_link"/>
    <child link=")" << p << R"(forearm_link"/>
    <axis xyz="0 0 1"/>
    <limit lower="-2.61" upper="2.61" effort="150" velocity="3.14"/>
  </joint>
  <joint name=")" << p << R"(wrist_1_joint" type="revolute">
    <origin xyz="-0.39501 0 0" rpy="0 0 0"/>
    <parent link=")" << p << R"(forearm_link"/>
    <child link=")" << p << R"(wrist_1_link"/>
    <axis xyz="0 0 1"/>
    <limit lower="-4.62" upper="1.48" effort="50" velocity="3.14"/>
  </joint>
  <joint name=")" << p << R"(wrist_2_joint" type="revolute">
    <origin xyz="0 0 0.1021" rpy="1.5708 0 0"/>
    <parent link=")" << p << R"(wrist_1_link"/>
    <child link=")" << p << R"(wrist_2_link"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.05" upper="3.05" effort="50" velocity="3.14"/>
  </joint>
  <joint name=")" << p << R"(wrist_3_joint" type="revolute">
    <origin xyz="0 0 0.102" rpy="-1.5708 0 0"/>
    <parent link=")" << p << R"(wrist_2_link"/>
    <child link=")" << p << R"(wrist_3_link"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.05" upper="3.05" effort="50" velocity="3.14"/>
  </joint>
  <joint name=")" << p << R"(wrist_3_link_to_flange" type="fixed">
    <origin xyz="0 0 0.1" rpy="0 0 0"/>
    <parent link=")" << p << R"(wrist_3_link"/>
    <child link=")" << p << R"(flange"/>
  </joint>
)";

  if (opt.has_gripper) {
    os << R"(  <link name=")" << p << R"(left_finger_link"/>
  <joint name=")" << p << R"(left_finger_joint" type="prismatic">
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <parent link=")" << p << R"(flange"/>
    <child link=")" << p << R"(left_finger_link"/>
    <axis xyz="1 0 0"/>
    <limit lower="0.0" upper="0.04" effort="140" velocity="0.1"/>
  </joint>
)";
  }

  os << R"(  <ros2_control name=")" << p << R"(fr_robot" type="system">
    <hardware>
      <plugin>fr_robot_driver/FrRobotHardwareInterface</plugin>
      <param name="tf_prefix">)" << p << R"(</param>
      <param name="namespace">)" << opt.ns << R"(</param>
      <param name="ip">127.0.0.1</param>
      <param name="emergency_peers">)" << opt.emergency_peers << R"(</param>
      <param name="state_port">)" << opt.state_port << R"(</param>
      <param name="rpc_port">)" << opt.rpc_port << R"(</param>
      <param name="instant_port">)" << opt.instant_port << R"(</param>
      <param name="cmd_t_ms">)" << opt.cmd_t_ms << R"(</param>
      <param name="update_rate_hz">)" << opt.update_rate_hz << R"(</param>
      <param name="pause_when_idle">)" << (opt.pause_when_idle ? "true" : "false") << R"(</param>
      <param name="allow_unverified_version">)" << (opt.allow_unverified_version ? "true" : "false") << R"(</param>
      <param name="model">)" << opt.model << R"(</param>
      <param name="allow_unknown_model">)" << (opt.allow_unknown_model ? "true" : "false") << R"(</param>
      <param name="fk_check">)" << (opt.fk_check ? "true" : "false") << R"(</param>
      <param name="fk_position_tolerance_mm">)" << opt.fk_pos_tol_mm << R"(</param>
      <param name="fk_angle_tolerance_deg">)" << opt.fk_ang_tol_deg << R"(</param>
      <param name="reconnect_interval_ms">)" << opt.reconnect_interval_ms << R"(</param>
      <param name="configure_first_frame_ms">)" << opt.configure_first_frame_ms << R"(</param>
      <param name="servoj_timeout_ms">)" << opt.servoj_timeout_ms << R"(</param>
      <param name="rpc_timeout_ms">)" << opt.rpc_timeout_ms << R"(</param>
      <param name="stop_timeout_ms">)" << opt.stop_timeout_ms << R"(</param>
      <param name="cmd_t_cooldown_ms">)" << opt.cmd_t_cooldown_ms << R"(</param>
      <param name="gripper_stable_ms">)" << opt.gripper_stable_ms << R"(</param>
      <param name="move_gripper_timeout_ms">)" << opt.move_gripper_timeout_ms << R"(</param>
      <param name="act_gripper_timeout_ms">)" << opt.act_gripper_timeout_ms << R"(</param>
)";
  if (opt.has_gripper) {
    os << R"(      <param name="gripper_joint">)" << p << R"(left_finger_joint</param>
      <param name="gripper_index">)" << opt.gripper_index << R"(</param>
)";
  }
  os << R"(    </hardware>
    <joint name=")" << p << R"(shoulder_pan_joint">
      <command_interface name="position"><param name="initial_value">0.0</param></command_interface>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="velocity"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="effort"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="effort_target"><param name="initial_value">0.0</param></state_interface>
    </joint>
    <joint name=")" << p << R"(shoulder_lift_joint">
      <command_interface name="position"><param name="initial_value">0.0</param></command_interface>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="velocity"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="effort"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="effort_target"><param name="initial_value">0.0</param></state_interface>
    </joint>
    <joint name=")" << p << R"(elbow_joint">
      <command_interface name="position"><param name="initial_value">0.0</param></command_interface>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="velocity"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="effort"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="effort_target"><param name="initial_value">0.0</param></state_interface>
    </joint>
    <joint name=")" << p << R"(wrist_1_joint">
      <command_interface name="position"><param name="initial_value">0.0</param></command_interface>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="velocity"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="effort"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="effort_target"><param name="initial_value">0.0</param></state_interface>
    </joint>
    <joint name=")" << p << R"(wrist_2_joint">
      <command_interface name="position"><param name="initial_value">0.0</param></command_interface>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="velocity"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="effort"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="effort_target"><param name="initial_value">0.0</param></state_interface>
    </joint>
    <joint name=")" << p << R"(wrist_3_joint">
      <command_interface name="position"><param name="initial_value">0.0</param></command_interface>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="velocity"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="effort"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="effort_target"><param name="initial_value">0.0</param></state_interface>
    </joint>
)";
  if (opt.has_gripper) {
    os << R"(    <joint name=")" << p << R"(left_finger_joint">
      <limits enable="false"/>
      <state_interface name="position"><param name="initial_value">0.0</param></state_interface>
      <state_interface name="velocity"><param name="initial_value">0.0</param></state_interface>
    </joint>
)";
  }
  os << R"(    <gpio name=")" << p << R"(fr_status">
      <state_interface name="fault_class"><param name="initial_value">0.0</param></state_interface>
    </gpio>
    <gpio name=")" << p << R"(speed_scaling">
      <state_interface name="speed_scaling_factor"><param name="initial_value">1.0</param></state_interface>
    </gpio>
  </ros2_control>
</robot>
)";
  return os.str();
}

inline fr_client_library::RawStateFrame makeHealthyZeroFrame()
{
  fr_client_library::RawStateFrame raw{};
  raw.robot_state = 1;
  raw.rbtEnableState = 1;
  raw.flange_cur_pos[0] = -820.01;
  raw.flange_cur_pos[1] = -202.1;
  raw.flange_cur_pos[2] = 50.0;
  raw.flange_cur_pos[3] = 90.0;
  raw.flange_cur_pos[4] = 0.0;
  raw.flange_cur_pos[5] = 0.0;
  return raw;
}

}  // namespace fr_robot_driver::test_support
