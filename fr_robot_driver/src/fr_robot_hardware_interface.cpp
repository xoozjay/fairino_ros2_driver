#include "fr_robot_driver/fr_robot_hardware_interface.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <tuple>
#include <utility>

#include "hardware_interface/lexical_casts.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace fr_robot_driver
{
namespace
{
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
// A point counts as changed above this: well above the float noise of the trajectory controller (a new
// goal accepted at speed_scaling 0 repeats the last command within ~1e-6 deg), far below any real motion.
constexpr double kPointChangeEpsDeg = 1e-4;
constexpr double kArmStationaryThresholdDegS = 0.5;
constexpr double kGripperMaxForceN = 140.0;
// Magic numbers: the controller's raw torque times these is joint-side torque in N*m.
constexpr std::array<double, 6> kTorqueScale{100.0, 100.0, 100.0, 100.0, 100.0, 100.0};
constexpr std::array<double, 6> kTorqueScaleFr3w{121.0, 121.0, 121.0, 101.0, 101.0, 101.0};
constexpr char kEffortTarget[] = "effort_target";

std::string getParamOr(
  const std::unordered_map<std::string, std::string> & params, const std::string & key,
  const std::string & fallback)
{
  auto it = params.find(key);
  return it != params.end() ? it->second : fallback;
}

bool getBoolOr(
  const std::unordered_map<std::string, std::string> & params, const std::string & key,
  bool fallback)
{
  auto it = params.find(key);
  if (it == params.end() || it->second.empty()) {
    return fallback;
  }
  return hardware_interface::parse_bool(it->second);
}

int getIntOr(
  const std::unordered_map<std::string, std::string> & params, const std::string & key,
  int fallback)
{
  auto it = params.find(key);
  if (it == params.end() || it->second.empty()) {
    return fallback;
  }
  return std::stoi(it->second);
}

double getDoubleOr(
  const std::unordered_map<std::string, std::string> & params, const std::string & key,
  double fallback)
{
  auto it = params.find(key);
  if (it == params.end() || it->second.empty()) {
    return fallback;
  }
  return hardware_interface::stod(it->second);
}

bool pointsDiffer(const std::array<double, 6> & a, const std::array<double, 6> & b)
{
  for (std::size_t i = 0; i < 6; ++i) {
    if (std::abs(a[i] - b[i]) > kPointChangeEpsDeg) {
      return true;
    }
  }
  return false;
}
}  // namespace

FrRobotHardwareInterface::~FrRobotHardwareInterface()
{
  if (plugin_node_) {
    if (auto exec = executor_weak_.lock()) {
      try {
        exec->remove_node(plugin_node_->get_node_base_interface());
      } catch (const std::exception &) {
      }
    }
  }
  if (gripper_timer_) {
    gripper_timer_->cancel();
    gripper_timer_.reset();
  }
  if (status_timer_) {
    status_timer_->cancel();
    status_timer_.reset();
  }
  emergency_link_.reset();
  gripper_action_srv_.reset();
  activate_srv_.reset();
  status_pub_.reset();
  plugin_node_.reset();

  if (state_receiver_) {
    state_receiver_->requestStop();
  }
  if (instant_worker_) {
    instant_worker_->requestStop();
  }
  if (cmd_worker_) {
    cmd_worker_->requestStop();
  }
  if (cmd_worker_) {
    cmd_worker_->join();
  }
  if (instant_worker_) {
    instant_worker_->join();
  }
  if (state_receiver_) {
    state_receiver_->join();
  }
}

bool FrRobotHardwareInterface::parseParams()
{
  const auto & p = info_.hardware_parameters;
  try {
    tf_prefix_ = getParamOr(p, "tf_prefix", "");
    ns_ = getParamOr(p, "namespace", "");
    ip_ = getParamOr(p, "ip", "192.168.58.2");
    state_port_ = static_cast<uint16_t>(getIntOr(p, "state_port", 20004));
    rpc_port_ = static_cast<uint16_t>(getIntOr(p, "rpc_port", 20003));
    instant_port_ = static_cast<uint16_t>(getIntOr(p, "instant_port", 8080));
    cmd_t_ms_ = getIntOr(p, "cmd_t_ms", 8);
    update_rate_hz_ = getIntOr(p, "update_rate_hz", 125);
    rt_priority_ = getIntOr(p, "rt_priority", 0);
    std::istringstream peers(getParamOr(p, "emergency_peers", ""));
    for (std::string topic; std::getline(peers, topic, ',');) {
      emergency_peers_.push_back(topic);
    }
    pause_when_idle_ = getBoolOr(p, "pause_when_idle", true);

    allow_unverified_version_ = getBoolOr(p, "allow_unverified_version", false);
    model_ = getParamOr(p, "model", "");
    torque_scale_ = (model_ == "fr3wml" || model_ == "fr3wms") ? kTorqueScaleFr3w : kTorqueScale;
    allow_unknown_model_ = getBoolOr(p, "allow_unknown_model", false);
    fk_check_ = getBoolOr(p, "fk_check", true);
    fk_pos_tol_mm_ = getDoubleOr(p, "fk_position_tolerance_mm", 10.0);
    fk_ang_tol_deg_ = getDoubleOr(p, "fk_angle_tolerance_deg", 1.0);

    gripper_joint_ = getParamOr(p, "gripper_joint", "");
    has_gripper_ = !gripper_joint_.empty();
    gripper_index_ = getIntOr(p, "gripper_index", 1);

    reconnect_interval_ms_ = getIntOr(p, "reconnect_interval_ms", 2000);
    configure_first_frame_ms_ = getIntOr(p, "configure_first_frame_ms", 2000);
    servoj_timeout_ms_ = getIntOr(p, "servoj_timeout_ms", 100);
    rpc_timeout_ms_ = getIntOr(p, "rpc_timeout_ms", 1000);
    stop_timeout_ms_ = getIntOr(p, "stop_timeout_ms", 1000);
    cmd_t_cooldown_ms_ = getIntOr(p, "cmd_t_cooldown_ms", 200);
    move_gripper_timeout_ms_ = getIntOr(p, "move_gripper_timeout_ms", 30000);
    gripper_stable_ms_ = getIntOr(p, "gripper_stable_ms", 300);
    act_gripper_timeout_ms_ = getIntOr(p, "act_gripper_timeout_ms", 3000);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Failed to parse hardware parameters: %s", e.what());
    return false;
  }

  if (cmd_t_ms_ <= 0 || update_rate_hz_ <= 0 ||
      (update_rate_hz_ * cmd_t_ms_) % 1000 != 0 ||
      (update_rate_hz_ * cmd_t_ms_) < 1000)
  {
    RCLCPP_ERROR(
      get_logger(),
      "Invalid update_rate_hz (%d) / cmd_t_ms (%d): update_rate_hz * cmd_t_ms / 1000 must be an integer >= 1",
      update_rate_hz_, cmd_t_ms_);
    return false;
  }
  decimation_ = (update_rate_hz_ * cmd_t_ms_) / 1000;

  if (has_gripper_ && (gripper_index_ < 1 || gripper_index_ > 16)) {
    RCLCPP_ERROR(get_logger(), "Invalid gripper_index %d (must be 1..16)", gripper_index_);
    return false;
  }

  arm_joint_names_ = {
    tf_prefix_ + "shoulder_pan_joint",
    tf_prefix_ + "shoulder_lift_joint",
    tf_prefix_ + "elbow_joint",
    tf_prefix_ + "wrist_1_joint",
    tf_prefix_ + "wrist_2_joint",
    tf_prefix_ + "wrist_3_joint",
  };
  return true;
}

bool FrRobotHardwareInterface::validateInterfaces() const
{
  for (const auto & jname : arm_joint_names_) {
    if (joint_command_interfaces_.find(jname + "/" + hardware_interface::HW_IF_POSITION) ==
        joint_command_interfaces_.end() ||
        joint_state_interfaces_.find(jname + "/" + hardware_interface::HW_IF_POSITION) ==
        joint_state_interfaces_.end() ||
        joint_state_interfaces_.find(jname + "/" + hardware_interface::HW_IF_VELOCITY) ==
        joint_state_interfaces_.end() ||
        joint_state_interfaces_.find(jname + "/" + hardware_interface::HW_IF_EFFORT) ==
        joint_state_interfaces_.end() ||
        joint_state_interfaces_.find(jname + "/" + kEffortTarget) == joint_state_interfaces_.end())
    {
      RCLCPP_ERROR(
        get_logger(), "Joint '%s' missing required position/velocity/effort/effort_target interfaces",
        jname.c_str());
      return false;
    }
  }

  const std::string fc_name = tf_prefix_ + "fr_status/fault_class";
  const std::string ss_name = tf_prefix_ + "speed_scaling/speed_scaling_factor";
  if (gpio_state_interfaces_.find(fc_name) == gpio_state_interfaces_.end() ||
      gpio_state_interfaces_.find(ss_name) == gpio_state_interfaces_.end())
  {
    RCLCPP_ERROR(get_logger(), "Missing required GPIO state interfaces '%s' or '%s'", fc_name.c_str(), ss_name.c_str());
    return false;
  }

  if (has_gripper_) {
    if (joint_state_interfaces_.find(gripper_joint_ + "/" + hardware_interface::HW_IF_POSITION) ==
        joint_state_interfaces_.end() ||
        joint_state_interfaces_.find(gripper_joint_ + "/" + hardware_interface::HW_IF_VELOCITY) ==
        joint_state_interfaces_.end())
    {
      RCLCPP_ERROR(
        get_logger(), "Gripper joint '%s' missing position/velocity state interfaces",
        gripper_joint_.c_str());
      return false;
    }
  }
  return true;
}

void FrRobotHardwareInterface::cacheInterfaceHandles()
{
  for (std::size_t i = 0; i < 6; ++i) {
    const auto & jname = arm_joint_names_[i];
    joint_pos_state_[i] =
      get_state_interface_handle(jname + "/" + hardware_interface::HW_IF_POSITION);
    joint_vel_state_[i] =
      get_state_interface_handle(jname + "/" + hardware_interface::HW_IF_VELOCITY);
    joint_eff_state_[i] =
      get_state_interface_handle(jname + "/" + hardware_interface::HW_IF_EFFORT);
    joint_eff_target_state_[i] = get_state_interface_handle(jname + "/" + kEffortTarget);
    joint_pos_cmd_[i] =
      get_command_interface_handle(jname + "/" + hardware_interface::HW_IF_POSITION);
  }
  fault_class_state_ = get_state_interface_handle(tf_prefix_ + "fr_status/fault_class");
  speed_scaling_state_ =
    get_state_interface_handle(tf_prefix_ + "speed_scaling/speed_scaling_factor");
  if (has_gripper_) {
    gripper_pos_state_ =
      get_state_interface_handle(gripper_joint_ + "/" + hardware_interface::HW_IF_POSITION);
    gripper_vel_state_ =
      get_state_interface_handle(gripper_joint_ + "/" + hardware_interface::HW_IF_VELOCITY);
  }
}

FrRobotHardwareInterface::CallbackReturn FrRobotHardwareInterface::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  if (!parseParams() || !validateInterfaces()) {
    return CallbackReturn::ERROR;
  }

  if (fk_check_) {
    std::string fk_err;
    if (!fk_checker_.initFromUrdf(info_.original_xml, tf_prefix_, fk_err)) {
      RCLCPP_ERROR(get_logger(), "FK initialization failed: %s", fk_err.c_str());
      return CallbackReturn::ERROR;
    }
  }

  gripper_slot_ = std::make_unique<GripperSlot>();

  StateReceiver::Options sr_opts;
  sr_opts.ip = ip_;
  sr_opts.port = state_port_;
  sr_opts.reconnect_interval_ms = reconnect_interval_ms_;
  sr_opts.has_gripper = has_gripper_;
  sr_opts.gripper_index = gripper_index_;

  state_receiver_ = std::make_unique<StateReceiver>(sr_opts, [this]() {
    if (cmd_worker_) {
      cmd_worker_->wake();
    }
  });
  instant_worker_ = std::make_unique<InstantWorker>(
    ip_, instant_port_, std::chrono::milliseconds(stop_timeout_ms_), rt_priority_, get_logger());

  CommandWorker::Options cw_opts;
  cw_opts.ip = ip_;
  cw_opts.rpc_port = rpc_port_;
  cw_opts.cmd_t_ms = cmd_t_ms_;
  cw_opts.rt_priority = rt_priority_;
  cw_opts.pause_when_idle = pause_when_idle_;
  cw_opts.allow_unverified_version = allow_unverified_version_;
  cw_opts.expected_model = model_;
  cw_opts.allow_unknown_model = allow_unknown_model_;
  cw_opts.fk_check = fk_check_;
  cw_opts.fk_pos_tol_mm = fk_pos_tol_mm_;
  cw_opts.fk_ang_tol_deg = fk_ang_tol_deg_;
  cw_opts.gripper_index = gripper_index_;
  cw_opts.configure_first_frame_ms = configure_first_frame_ms_;
  cw_opts.servoj_timeout_ms = servoj_timeout_ms_;
  cw_opts.rpc_timeout_ms = rpc_timeout_ms_;
  cw_opts.cmd_t_cooldown_ms = cmd_t_cooldown_ms_;
  cw_opts.move_gripper_timeout_ms = move_gripper_timeout_ms_;
  cw_opts.gripper_stable_ms = gripper_stable_ms_;
  cw_opts.act_gripper_timeout_ms = act_gripper_timeout_ms_;

  cmd_worker_ = std::make_unique<CommandWorker>(
    cw_opts, get_logger(), *state_receiver_, *instant_worker_, *gripper_slot_, fk_checker_);
  status_reporter_ = std::make_unique<StatusReporter>(
    info_.name, ip_, has_gripper_, gripper_index_);

  state_receiver_->start();
  instant_worker_->start();
  cmd_worker_->start();

  // Create plugin node <ns>/<p>fr_robot_hw on controller_manager's executor.
  executor_weak_ = params.executor;
  std::string clean_ns = ns_;
  while (!clean_ns.empty() && clean_ns.front() == '/') {
    clean_ns.erase(clean_ns.begin());
  }
  const std::string node_ns = clean_ns.empty() ? "/" : ("/" + clean_ns);
  const std::string node_name = tf_prefix_ + "fr_robot_hw";

  plugin_node_ = std::make_shared<rclcpp::Node>(node_name, node_ns);

  cbg_status_ = plugin_node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  status_pub_ = plugin_node_->create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
    "~/status", rclcpp::QoS(1).transient_local());
  status_timer_ = plugin_node_->create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&FrRobotHardwareInterface::statusTimerCallback, this), cbg_status_);

  emergency_link_ = std::make_unique<EmergencyLink>(
    *plugin_node_, emergency_peers_, [this]() {
      // On this hardware the emergency stop cuts the control box's power, so it shows as a lost link
      // (class 3), which lasts until the operator configures the hardware again.
      return classifyFault(
        state_receiver_->readExec(), expected_link_loss_count_.load(std::memory_order_acquire),
        false) >= 2;
    });

  if (has_gripper_) {
    cbg_activate_ =
      plugin_node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    activate_srv_ = plugin_node_->create_service<std_srvs::srv::Trigger>(
      "~/gripper/activate",
      std::bind(
        &FrRobotHardwareInterface::handleGripperActivate, this,
        std::placeholders::_1, std::placeholders::_2),
      rclcpp::ServicesQoS(), cbg_activate_);

    cbg_gripper_action_ =
      plugin_node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    gripper_action_srv_ = rclcpp_action::create_server<GripperAction>(
      plugin_node_,
      "gripper_controller/gripper_cmd",
      std::bind(
        &FrRobotHardwareInterface::handleGripperGoal, this,
        std::placeholders::_1, std::placeholders::_2),
      std::bind(&FrRobotHardwareInterface::handleGripperCancel, this, std::placeholders::_1),
      std::bind(&FrRobotHardwareInterface::handleGripperAccepted, this, std::placeholders::_1),
      rcl_action_server_get_default_options(),
      cbg_gripper_action_);

    gripper_timer_ = plugin_node_->create_wall_timer(
      std::chrono::milliseconds(20),
      std::bind(&FrRobotHardwareInterface::gripperTimerCallback, this), cbg_gripper_action_);
  }

  if (auto exec = executor_weak_.lock()) {
    exec->add_node(plugin_node_->get_node_base_interface());
  }

  hw_state_.store(HardwareState::Unconfigured, std::memory_order_release);
  return CallbackReturn::SUCCESS;
}

FrRobotHardwareInterface::CallbackReturn FrRobotHardwareInterface::on_configure(
  const rclcpp_lifecycle::State &)
{
  cacheInterfaceHandles();

  const auto timeout = std::chrono::milliseconds(
    configure_first_frame_ms_ + 5 * rpc_timeout_ms_ + stop_timeout_ms_ + 1000);
  const auto res = cmd_worker_->configure(timeout);
  if (!res.ok) {
    RCLCPP_ERROR(get_logger(), "on_configure failed: %s", res.detail.c_str());
    hw_state_.store(HardwareState::Unconfigured, std::memory_order_release);
    return CallbackReturn::FAILURE;
  }

  expected_link_loss_count_.store(
    cmd_worker_->configuredLinkLossCount(), std::memory_order_release);
  protective_stop_.store(ProtectiveStop::None, std::memory_order_release);
  hw_state_.store(HardwareState::Inactive, std::memory_order_release);
  return CallbackReturn::SUCCESS;
}

FrRobotHardwareInterface::CallbackReturn FrRobotHardwareInterface::on_cleanup(
  const rclcpp_lifecycle::State &)
{
  hw_state_.store(HardwareState::Unconfigured, std::memory_order_release);
  const StateSnapshot snap = state_receiver_->readExec();
  gripper_slot_->abortPendingAndFlagInflight(snap.gripper_opening_m);
  cmd_worker_->requestCleanup();
  std::ignore = cmd_worker_->waitForOffline(std::chrono::milliseconds(500));
  return CallbackReturn::SUCCESS;
}

FrRobotHardwareInterface::CallbackReturn FrRobotHardwareInterface::on_shutdown(
  const rclcpp_lifecycle::State &)
{
  hw_state_.store(HardwareState::Finalized, std::memory_order_release);
  const StateSnapshot snap = state_receiver_->readExec();
  gripper_slot_->abortAllImmediately(snap.gripper_opening_m);
  cmd_worker_->requestCleanup();
  stopStreamUnlessFaulted();
  std::ignore = cmd_worker_->waitForOffline(std::chrono::milliseconds(500));
  return CallbackReturn::SUCCESS;
}

FrRobotHardwareInterface::CallbackReturn FrRobotHardwareInterface::on_activate(
  const rclcpp_lifecycle::State &)
{
  // 1. Verify fresh state frame, no estop, and CommandWorker back in NoSession within 3s.
  StateSnapshot snap = state_receiver_->readExec();
  const uint64_t expected_losses = expected_link_loss_count_.load(std::memory_order_acquire);
  if (!snap.link_up || snap.link_loss_count != expected_losses) {
    RCLCPP_ERROR(get_logger(), "on_activate rejected: no fresh state frame");
    return CallbackReturn::FAILURE;
  }
  if (classifyRobotFault(snap.raw) == 2) {
    RCLCPP_ERROR(get_logger(), "on_activate rejected: emergency stop active");
    return CallbackReturn::FAILURE;
  }
  const auto linked_estop = [this]() {
      if (!emergency_link_->active()) {
        return false;
      }
      RCLCPP_ERROR(
        get_logger(), "on_activate rejected: linked emergency stop of %s",
        emergency_link_->describe().c_str());
      return true;
    };
  if (linked_estop()) {
    return CallbackReturn::FAILURE;
  }
  if (!cmd_worker_->waitForNoSession(std::chrono::milliseconds(3000))) {
    RCLCPP_ERROR(
      get_logger(), "on_activate rejected: CommandWorker did not return to NoSession within 3s");
    return CallbackReturn::FAILURE;
  }

  const auto req_timeout = std::chrono::milliseconds(rpc_timeout_ms_ + 500);

  // 2. ResetAllError (only triggered by operator-initiated activate); judge solely by state frames
  // within 1s (controller error codes are logged, never escalated).
  std::ignore = cmd_worker_->resetAllError(req_timeout);

  const auto fault_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(1000);
  snap = state_receiver_->readExec();
  while (snap.link_up && snap.link_loss_count == expected_losses &&
         classifyRobotFault(snap.raw) != 0)
  {
    if (std::chrono::steady_clock::now() >= fault_deadline) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(4));
    snap = state_receiver_->readExec();
  }
  if (!snap.link_up || snap.link_loss_count != expected_losses) {
    RCLCPP_ERROR(get_logger(), "on_activate failed: state stream link lost");
    cmd_worker_->requestDeactivate();
    return CallbackReturn::FAILURE;
  }
  if (classifyRobotFault(snap.raw) != 0) {
    RCLCPP_ERROR(
      get_logger(), "on_activate failed: robot fault did not clear (%s)",
      describeRobotFault(snap.raw).c_str());
    cmd_worker_->requestDeactivate();
    return CallbackReturn::FAILURE;
  }

  // 3. FK cross-check.
  if (fk_check_) {
    const auto fk = fk_checker_.check(
      snap.raw.q_deg, snap.raw.flange_pose, fk_pos_tol_mm_, fk_ang_tol_deg_);
    if (!fk.ok) {
      RCLCPP_ERROR(get_logger(), "on_activate FK cross-check failed: %s", fk.detail.c_str());
      cmd_worker_->requestDeactivate();
      return CallbackReturn::FAILURE;
    }
  }

  // The steps above can take seconds.
  if (linked_estop()) {
    cmd_worker_->requestDeactivate();
    return CallbackReturn::FAILURE;
  }

  // 4. Seed joint command interfaces, last_cmd_deg_, and clear protective stop.
  for (std::size_t i = 0; i < 6; ++i) {
    last_cmd_deg_[i] = snap.raw.q_deg[i];
    const double q_rad = snap.raw.q_deg[i] * kDegToRad;
    std::ignore = set_command(joint_pos_cmd_[i], q_rad, true);
    std::ignore = set_state(joint_pos_state_[i], q_rad, true);
    std::ignore = set_state(joint_vel_state_[i], snap.raw.qd_deg_s[i] * kDegToRad, true);
    std::ignore = set_state(joint_eff_state_[i], snap.raw.tau_raw[i] * torque_scale_[i], true);
    std::ignore =
      set_state(joint_eff_target_state_[i], snap.raw.tau_target_raw[i] * torque_scale_[i], true);
  }
  protective_stop_.store(ProtectiveStop::None, std::memory_order_release);
  write_tick_ = 0;
  rt_zero_scaled_gen_ = 0;

  // 5. ServoMoveStart.
  const auto start_res = cmd_worker_->servoMoveStart(
    req_timeout + std::chrono::milliseconds(stop_timeout_ms_));   // may reconnect TCP 8080
  if (!start_res.ok) {
    RCLCPP_ERROR(get_logger(), "on_activate ServoMoveStart failed: %s", start_res.detail.c_str());
    cmd_worker_->requestDeactivate();
    return CallbackReturn::FAILURE;
  }

  hw_state_.store(HardwareState::Active, std::memory_order_release);
  return CallbackReturn::SUCCESS;
}

FrRobotHardwareInterface::CallbackReturn FrRobotHardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State &)
{
  hw_state_.store(HardwareState::Inactive, std::memory_order_release);
  cmd_worker_->clearSessionFaultStop();
  cmd_worker_->requestDeactivate();
  stopStreamUnlessFaulted();
  return CallbackReturn::SUCCESS;
}

int FrRobotHardwareInterface::faultClass(const StateSnapshot & snap) const
{
  return classifyFault(
    snap, expected_link_loss_count_.load(std::memory_order_acquire),
    protective_stop_.load(std::memory_order_acquire) != ProtectiveStop::None);
}

void FrRobotHardwareInterface::stopStreamUnlessFaulted()
{
  // readRt(): lifecycle callbacks and read()/write() never run concurrently (component mutex).
  const int fault = classifyFault(
    state_receiver_->readRt(), expected_link_loss_count_.load(std::memory_order_acquire), false);
  if (fault == 0) {
    cmd_worker_->stopStreamNow();
  }
}

FrRobotHardwareInterface::CallbackReturn FrRobotHardwareInterface::on_error(
  const rclcpp_lifecycle::State &)
{
  hw_state_.store(HardwareState::Unconfigured, std::memory_order_release);
  cmd_worker_->notifyFault();
  return CallbackReturn::SUCCESS;
}

FrRobotHardwareInterface::return_type FrRobotHardwareInterface::read(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  const StateSnapshot & snap = state_receiver_->readRt();
  const int fc = faultClass(snap);

  std::ignore = set_state(fault_class_state_, static_cast<double>(fc), false);
  if (fc == 3) {
    cmd_worker_->notifyFault();
    return return_type::ERROR;
  }

  for (std::size_t i = 0; i < 6; ++i) {
    std::ignore = set_state(joint_pos_state_[i], snap.raw.q_deg[i] * kDegToRad, false);
    std::ignore = set_state(joint_vel_state_[i], snap.raw.qd_deg_s[i] * kDegToRad, false);
    std::ignore = set_state(joint_eff_state_[i], snap.raw.tau_raw[i] * torque_scale_[i], false);
    std::ignore =
      set_state(joint_eff_target_state_[i], snap.raw.tau_target_raw[i] * torque_scale_[i], false);
  }

  const bool busy = cmd_worker_->isGripperBusy();
  const bool ss_ok = set_state(speed_scaling_state_, busy ? 0.0 : 1.0, false);
  if (busy && ss_ok && cmd_worker_->gripperGate() == CommandWorker::GripperGate::Pending) {
    rt_zero_scaled_gen_ = cmd_worker_->gripperPendingGen();
  } else {
    rt_zero_scaled_gen_ = 0;
  }

  if (has_gripper_) {
    std::ignore = set_state(gripper_pos_state_, snap.gripper_opening_m, false);
    std::ignore = set_state(gripper_vel_state_, 0.0, false);
  }

  if (fc != 0) {
    cmd_worker_->notifyFault();
  }
  return return_type::OK;
}

FrRobotHardwareInterface::return_type FrRobotHardwareInterface::write(
  const rclcpp::Time &, const rclcpp::Duration &)
{
  const StateSnapshot & snap = state_receiver_->readRt();
  const int fc = faultClass(snap);
  if (fc != 0 || cmd_worker_->sessionFaultStopped()) {
    cmd_worker_->notifyFault();
    return return_type::DEACTIVATE;
  }
  if (emergency_link_->active()) {
    return return_type::DEACTIVATE;   // on_deactivate() sends STOP
  }

  std::array<double, 6> q_deg{};
  for (std::size_t i = 0; i < 6; ++i) {
    double q_rad = 0.0;
    if (!get_command(joint_pos_cmd_[i], q_rad, false)) {
      q_deg[i] = last_cmd_deg_[i];
    } else {
      q_deg[i] = q_rad * kRadToDeg;
    }
  }
  const bool changed = pointsDiffer(q_deg, last_cmd_deg_);

  const auto gate = cmd_worker_->gripperGate();
  if (gate == CommandWorker::GripperGate::Confirmed) {
    if (changed) {
      protective_stop_.store(ProtectiveStop::ArmMovedDuringGripper, std::memory_order_release);
      std::ignore = set_state(fault_class_state_, 1.0, false);
      cmd_worker_->notifyProtectiveStop();
      return return_type::DEACTIVATE;
    }
    return return_type::OK;
  }

  if (gate == CommandWorker::GripperGate::Pending) {
    if (changed) {
      cmd_worker_->abortGripperPendingFromRt();
    } else {
      if (rt_zero_scaled_gen_ != 0 && rt_zero_scaled_gen_ == cmd_worker_->gripperPendingGen()) {
        cmd_worker_->confirmGripperFromRt(rt_zero_scaled_gen_);
      }
      return return_type::OK;
    }
  }

  if (++write_tick_ < decimation_) {
    return return_type::OK;
  }
  write_tick_ = 0;

  if (changed || !pause_when_idle_) {
    if (!cmd_worker_->pushPoint(q_deg, changed)) {
      protective_stop_.store(ProtectiveStop::PointQueueFull, std::memory_order_release);
      std::ignore = set_state(fault_class_state_, 1.0, false);
      cmd_worker_->notifyProtectiveStop();
      return return_type::DEACTIVATE;
    }
    last_cmd_deg_ = q_deg;
  }
  return return_type::OK;
}

void FrRobotHardwareInterface::handleGripperActivate(
  const std_srvs::srv::Trigger::Request::SharedPtr,
  std_srvs::srv::Trigger::Response::SharedPtr res)
{
  const HardwareState hs = hw_state_.load(std::memory_order_acquire);
  if (hs != HardwareState::Inactive && hs != HardwareState::Active) {
    res->success = false;
    res->message = "hardware is not configured";
    return;
  }

  const StateSnapshot snap = state_receiver_->readExec();
  const uint64_t expected_losses = expected_link_loss_count_.load(std::memory_order_acquire);
  if (!snap.link_up || snap.link_loss_count != expected_losses) {
    res->success = false;
    res->message = "no fresh state frame";
    return;
  }

  if (isGripperActive(snap.raw, gripper_index_) && snap.raw.gripper_fault == 0) {
    res->success = false;
    res->message = "gripper is already active";
    return;
  }

  if (cmd_worker_->isGripperBusy()) {
    res->success = false;
    res->message = "gripper is busy";
    return;
  }

  if (protective_stop_.load(std::memory_order_acquire) != ProtectiveStop::None) {
    res->success = false;
    res->message = "protective stop active";
    return;
  }

  if (emergency_link_->active()) {
    res->success = false;
    res->message = "linked emergency stop of " + emergency_link_->describe();
    return;
  }

  if (classifyRobotFault(snap.raw) != 0) {
    res->success = false;
    res->message = "robot fault active: " + describeRobotFault(snap.raw);
    return;
  }

  if (!cmd_worker_->isIdle()) {
    res->success = false;
    res->message = "arm command state machine is not idle";
    return;
  }

  for (double qd : snap.raw.qd_deg_s) {
    if (std::abs(qd) > kArmStationaryThresholdDegS) {
      res->success = false;
      res->message = "arm is moving";
      return;
    }
  }

  const auto act_res = cmd_worker_->activateGripper(
    std::chrono::milliseconds(act_gripper_timeout_ms_ + rpc_timeout_ms_ + 500));
  res->success = act_res.ok;
  res->message = act_res.detail;
}

rclcpp_action::GoalResponse FrRobotHardwareInterface::handleGripperGoal(
  const rclcpp_action::GoalUUID &, std::shared_ptr<const GripperAction::Goal> goal)
{
  if (!goal || goal->command.position.size() != 1 ||
      !std::isfinite(goal->command.position[0]))
  {
    RCLCPP_WARN(get_logger(), "Gripper goal rejected: position must have 1 finite value");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (hw_state_.load(std::memory_order_acquire) != HardwareState::Active) {
    RCLCPP_WARN(get_logger(), "Gripper goal rejected: hardware not Active");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (emergency_link_->active()) {
    RCLCPP_WARN(
      get_logger(), "Gripper goal rejected: linked emergency stop of %s",
      emergency_link_->describe().c_str());
    return rclcpp_action::GoalResponse::REJECT;
  }

  const StateSnapshot snap = state_receiver_->readExec();
  const int fc = faultClass(snap);
  if (fc != 0 || !isGripperActive(snap.raw, gripper_index_) || snap.raw.gripper_fault != 0) {
    RCLCPP_WARN(get_logger(), "Gripper goal rejected: gripper unavailable (fc=%d)", fc);
    return rclcpp_action::GoalResponse::REJECT;
  }
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse FrRobotHardwareInterface::handleGripperCancel(
  std::shared_ptr<GripperGoalHandle> goal_handle)
{
  const StateSnapshot snap = state_receiver_->readExec();
  if (gripper_slot_->requestCancel(goal_handle, snap.gripper_opening_m)) {
    cmd_worker_->wake();
    return rclcpp_action::CancelResponse::ACCEPT;
  }
  return rclcpp_action::CancelResponse::REJECT;
}

void FrRobotHardwareInterface::handleGripperAccepted(std::shared_ptr<GripperGoalHandle> goal_handle)
{
  const auto goal = goal_handle->get_goal();
  const double pos_m = std::clamp(goal->command.position[0], 0.0, kGripperMaxOpeningM);
  const int pos_pct =
    std::clamp(static_cast<int>(std::lround((pos_m / kGripperMaxOpeningM) * 100.0)), 0, 100);

  int force_pct = 20;
  if (!goal->command.effort.empty() && std::isfinite(goal->command.effort[0]) &&
      goal->command.effort[0] > 0.0)
  {
    force_pct = std::clamp(
      static_cast<int>(std::lround((goal->command.effort[0] / kGripperMaxForceN) * 100.0)),
      1, 100);
  }

  const StateSnapshot snap = state_receiver_->readExec();
  auto preempted = gripper_slot_->acceptNewGoal(std::move(goal_handle), pos_pct, force_pct);
  if (preempted) {
    auto res = std::make_shared<GripperAction::Result>();
    res->state.name = {gripper_joint_};
    res->state.position = {snap.gripper_opening_m};
    res->state.velocity = {0.0};
    preempted->abort(res);
  }
  cmd_worker_->wake();
}

void FrRobotHardwareInterface::gripperTimerCallback()
{
  const StateSnapshot snap = state_receiver_->readExec();
  const HardwareState hs = hw_state_.load(std::memory_order_acquire);
  const int fc = faultClass(snap);

  if (hs != HardwareState::Active || fc != 0 || emergency_link_->active() ||
      !isGripperActive(snap.raw, gripper_index_) || snap.raw.gripper_fault != 0)
  {
    gripper_slot_->abortPendingAndFlagInflight(snap.gripper_opening_m);
    cmd_worker_->wake();
  }

  const auto completed = gripper_slot_->drainCompleted();
  for (const auto & item : completed) {
    auto res = std::make_shared<GripperAction::Result>();
    res->state.name = {gripper_joint_};
    res->state.position = {item.position_m};
    res->state.velocity = {0.0};
    res->reached_goal = item.reached_goal;
    res->stalled = item.stalled;

    if (!item.handle->is_active()) {
      continue;
    }
    switch (item.status) {
      case GripperSlot::GoalTerminalStatus::Succeeded:
        item.handle->succeed(res);
        break;
      case GripperSlot::GoalTerminalStatus::Aborted:
        item.handle->abort(res);
        break;
      case GripperSlot::GoalTerminalStatus::Canceled:
        item.handle->canceled(res);
        break;
    }
  }

  auto active_fb = gripper_slot_->activeFeedbackHandle();
  if (active_fb && active_fb->is_executing()) {
    auto fb = std::make_shared<GripperAction::Feedback>();
    fb->state.name = {gripper_joint_};
    fb->state.position = {snap.gripper_opening_m};
    fb->state.velocity = {0.0};
    active_fb->publish_feedback(fb);
  }
}

void FrRobotHardwareInterface::statusTimerCallback()
{
  StatusReporter::Input in;
  in.snap = state_receiver_->readExec();
  in.hw_state = hw_state_.load(std::memory_order_acquire);
  in.cmd_state = cmd_worker_->state();
  in.gripper_busy = cmd_worker_->isGripperBusy();
  in.protective_stop = protective_stop_.load(std::memory_order_acquire);
  in.linked_estop = emergency_link_->describe();
  in.expected_link_loss_count = expected_link_loss_count_.load(std::memory_order_acquire);
  in.gripper_command_failures = cmd_worker_->gripperCommandFailures();
  in.now_steady = std::chrono::steady_clock::now();
  in.now_utc = std::chrono::system_clock::now();

  diagnostic_msgs::msg::DiagnosticStatus msg;
  if (status_reporter_->evaluate(in, msg)) {
    status_pub_->publish(msg);
  }
}

}  // namespace fr_robot_driver

PLUGINLIB_EXPORT_CLASS(
  fr_robot_driver::FrRobotHardwareInterface, hardware_interface::SystemInterface)
