// ros2_control SystemInterface plugin for Fairino cobots (firmware 3.8.4).
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "control_msgs/action/parallel_gripper_command.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "fr_robot_driver/command_worker.hpp"
#include "fr_robot_driver/emergency_link.hpp"
#include "fr_robot_driver/fk_checker.hpp"
#include "fr_robot_driver/gripper_slot.hpp"
#include "fr_robot_driver/instant_worker.hpp"
#include "fr_robot_driver/state_receiver.hpp"
#include "fr_robot_driver/state_snapshot.hpp"
#include "fr_robot_driver/status_reporter.hpp"
#include "hardware_interface/handle.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace fr_robot_driver
{
class FrRobotHardwareInterface : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = hardware_interface::CallbackReturn;
  using return_type = hardware_interface::return_type;
  using GripperAction = control_msgs::action::ParallelGripperCommand;
  using GripperGoalHandle = rclcpp_action::ServerGoalHandle<GripperAction>;

  FrRobotHardwareInterface() = default;
  ~FrRobotHardwareInterface() override;

  CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  // Exposed for integration tests.
  rclcpp::Node::SharedPtr pluginNode() const { return plugin_node_; }

private:
  bool parseParams();
  bool validateInterfaces() const;
  void cacheInterfaceHandles();
  // Faults of this machine only. The linked emergency stop is a condition of its own,
  // emergency_link_->active(): this controller is healthy then and does not stop by itself. RT-safe.
  int faultClass(const StateSnapshot & snap) const;
  // Immediate STOP, unless a fault has already made the controller stop by itself.
  void stopStreamUnlessFaulted();

  void handleGripperActivate(
    const std_srvs::srv::Trigger::Request::SharedPtr req,
    std_srvs::srv::Trigger::Response::SharedPtr res);
  rclcpp_action::GoalResponse handleGripperGoal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const GripperAction::Goal> goal);
  rclcpp_action::CancelResponse handleGripperCancel(
    std::shared_ptr<GripperGoalHandle> goal_handle);
  void handleGripperAccepted(std::shared_ptr<GripperGoalHandle> goal_handle);
  void gripperTimerCallback();
  void statusTimerCallback();

  std::string tf_prefix_;
  std::string ns_;
  std::string ip_ = "192.168.58.2";
  uint16_t state_port_ = 20004;
  uint16_t rpc_port_ = 20003;
  uint16_t instant_port_ = 8080;
  std::vector<std::string> emergency_peers_;
  int cmd_t_ms_ = 8;
  int update_rate_hz_ = 125;
  int decimation_ = 1;
  int rt_priority_ = 0;
  bool pause_when_idle_ = true;

  bool allow_unverified_version_ = false;
  std::string model_;
  std::array<double, 6> torque_scale_{};
  bool allow_unknown_model_ = false;
  bool fk_check_ = true;
  double fk_pos_tol_mm_ = 10.0;
  double fk_ang_tol_deg_ = 1.0;

  bool has_gripper_ = false;
  std::string gripper_joint_;
  int gripper_index_ = 1;

  int reconnect_interval_ms_ = 2000;
  int configure_first_frame_ms_ = 2000;
  int servoj_timeout_ms_ = 100;
  int rpc_timeout_ms_ = 1000;
  int stop_timeout_ms_ = 1000;
  int cmd_t_cooldown_ms_ = 200;
  int move_gripper_timeout_ms_ = 30000;
  int gripper_stable_ms_ = 300;
  int act_gripper_timeout_ms_ = 3000;

  std::array<std::string, 6> arm_joint_names_{};
  std::array<hardware_interface::StateInterface::SharedPtr, 6> joint_pos_state_{};
  std::array<hardware_interface::StateInterface::SharedPtr, 6> joint_vel_state_{};
  std::array<hardware_interface::StateInterface::SharedPtr, 6> joint_eff_state_{};
  std::array<hardware_interface::StateInterface::SharedPtr, 6> joint_eff_target_state_{};
  std::array<hardware_interface::CommandInterface::SharedPtr, 6> joint_pos_cmd_{};
  hardware_interface::StateInterface::SharedPtr fault_class_state_;
  hardware_interface::StateInterface::SharedPtr speed_scaling_state_;
  hardware_interface::StateInterface::SharedPtr gripper_pos_state_;
  hardware_interface::StateInterface::SharedPtr gripper_vel_state_;

  FkChecker fk_checker_;
  std::unique_ptr<GripperSlot> gripper_slot_;
  std::unique_ptr<StateReceiver> state_receiver_;
  std::unique_ptr<InstantWorker> instant_worker_;
  std::unique_ptr<CommandWorker> cmd_worker_;
  std::unique_ptr<StatusReporter> status_reporter_;

  std::atomic<HardwareState> hw_state_{HardwareState::Unconfigured};
  std::atomic<uint64_t> expected_link_loss_count_{0};
  std::atomic<ProtectiveStop> protective_stop_{ProtectiveStop::None};

  // RT-thread-only state (read() / write() / on_activate()):
  uint64_t rt_zero_scaled_gen_ = 0;
  int write_tick_ = 0;
  std::array<double, 6> last_cmd_deg_{};

  // ROS entities hosted on <ns>/<p>fr_robot_hw:
  rclcpp::Executor::WeakPtr executor_weak_;
  rclcpp::Node::SharedPtr plugin_node_;
  std::unique_ptr<EmergencyLink> emergency_link_;
  rclcpp::CallbackGroup::SharedPtr cbg_activate_;
  rclcpp::CallbackGroup::SharedPtr cbg_gripper_action_;
  rclcpp::CallbackGroup::SharedPtr cbg_status_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr activate_srv_;
  rclcpp_action::Server<GripperAction>::SharedPtr gripper_action_srv_;
  rclcpp::TimerBase::SharedPtr gripper_timer_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

}  // namespace fr_robot_driver
