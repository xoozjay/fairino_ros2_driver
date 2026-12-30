#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <memory>
#include <thread>
#include <unordered_map>

#include "fake_controller.hpp"
#include "fr_robot_driver/command_worker.hpp"
#include "fr_robot_driver/fk_checker.hpp"
#include "fr_robot_driver/fr_robot_hardware_interface.hpp"
#include "fr_robot_driver/gripper_slot.hpp"
#include "fr_robot_driver/instant_worker.hpp"
#include "fr_robot_driver/state_receiver.hpp"
#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/hardware_component.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "test_urdf_helper.hpp"

using namespace std::chrono_literals;
using fr_robot_driver::test_support::waitUntil;

namespace
{
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

struct TestRig
{
  std::unique_ptr<fr_client_library::FakeController> ctrl;
  std::unique_ptr<hardware_interface::HardwareComponent> hw;
  std::unordered_map<std::string, hardware_interface::StateInterface::ConstSharedPtr> states;
  std::unordered_map<std::string, hardware_interface::CommandInterface::SharedPtr> cmds;
  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);

  void setup(
    fr_robot_driver::test_support::UrdfOptions opt,
    std::chrono::milliseconds state_period = 8ms)
  {
    fr_client_library::FakeController::Options fopt;
    fopt.state_period = state_period;
    ctrl = std::make_unique<fr_client_library::FakeController>(fopt);
    ctrl->setVersionInfo("FR5-V1-002(V6.0)", "v3.8.4.2", "v3.8.4");
    ctrl->setState(fr_robot_driver::test_support::makeHealthyZeroFrame());
    opt.state_port = ctrl->statePort();
    opt.rpc_port = ctrl->rpcPort();
    opt.instant_port = ctrl->instantPort();

    const std::string urdf = fr_robot_driver::test_support::makeFairino5Urdf(opt);
    const auto infos = hardware_interface::parse_control_resources_from_urdf(urdf);
    ASSERT_EQ(infos.size(), 1u);

    hw = std::make_unique<hardware_interface::HardwareComponent>(
      std::make_unique<fr_robot_driver::FrRobotHardwareInterface>());
    hardware_interface::HardwareComponentParams params;
    params.hardware_info = infos[0];
    params.clock = clock;
    params.logger = rclcpp::get_logger("test_driver");
    const auto & st = hw->initialize(params);
    ASSERT_EQ(st.id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);

    for (const auto & s : hw->export_state_interfaces()) {
      states[s->get_name()] = s;
    }
    for (const auto & c : hw->export_command_interfaces()) {
      cmds[c->get_name()] = c;
    }
  }

  void cycle()
  {
    const auto now = clock->now();
    const auto period = rclcpp::Duration::from_seconds(0.008);
    hw->read(now, period);
    if (hw->get_lifecycle_id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      hw->write(now, period);
    }
  }

  double getState(const std::string & name) const
  {
    double v = 0.0;
    EXPECT_TRUE(states.at(name)->get_value(v, true));
    return v;
  }

  void setCmd(const std::string & name, double val)
  {
    EXPECT_TRUE(cmds.at(name)->set_value(val, true));
  }
};

class DriverServoAndFaultsTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
};

TEST_F(DriverServoAndFaultsTest, RejectsInvalidDecimationInInitAndAcceptsValidDecimation)
{
  {
    fr_robot_driver::test_support::UrdfOptions opt;
    opt.cmd_t_ms = 8;
    opt.update_rate_hz = 100;  // 100 * 8 / 1000 = 0.8 (not integer >= 1)
    const std::string urdf = fr_robot_driver::test_support::makeFairino5Urdf(opt);
    const auto infos = hardware_interface::parse_control_resources_from_urdf(urdf);
    hardware_interface::HardwareComponent hw(
      std::make_unique<fr_robot_driver::FrRobotHardwareInterface>());
    hardware_interface::HardwareComponentParams params;
    params.hardware_info = infos[0];
    params.clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
    params.logger = rclcpp::get_logger("test_decimation_bad");
    EXPECT_EQ(hw.initialize(params).id(), lifecycle_msgs::msg::State::PRIMARY_STATE_FINALIZED);
  }

  // Valid decimation = 2 (250 Hz * 8 ms / 1000 = 2): 6 writes produce 3 ServoJ calls.
  TestRig rig;
  fr_robot_driver::test_support::UrdfOptions opt;
  opt.cmd_t_ms = 8;
  opt.update_rate_hz = 250;
  rig.setup(opt);
  ASSERT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  for (int i = 1; i <= 6; ++i) {
    rig.setCmd("shoulder_pan_joint/position", i * 0.5 * kDegToRad);
    rig.cycle();
    if (i % 2 == 0) {
      ASSERT_TRUE(waitUntil([&]() {
        return rig.ctrl->servoJCalls().size() >= static_cast<std::size_t>(i / 2);
      }));
    }
  }
  EXPECT_EQ(rig.ctrl->servoJCalls().size(), 3u);
  EXPECT_NEAR(rig.ctrl->servoJCalls()[0].q_deg[0], 1.0, 1e-5);
  EXPECT_NEAR(rig.ctrl->servoJCalls()[1].q_deg[0], 2.0, 1e-5);
  EXPECT_NEAR(rig.ctrl->servoJCalls()[2].q_deg[0], 3.0, 1e-5);
}

TEST_F(DriverServoAndFaultsTest, ConfigureChecksVersionModelAndFk)
{
  {
    TestRig rig;
    fr_robot_driver::test_support::UrdfOptions opt;
    rig.setup(opt);
    rig.ctrl->setVersionInfo("FR5-V1-002(V6.0)", "v3.9.0", "v3.9.0");
    EXPECT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  }
  {
    TestRig rig;
    fr_robot_driver::test_support::UrdfOptions opt;
    opt.model = "fairino3_v6";
    rig.setup(opt);
    EXPECT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  }
  {
    TestRig rig;
    fr_robot_driver::test_support::UrdfOptions opt;
    rig.setup(opt);
    rig.ctrl->modifyState([](auto & f) { f.flange_cur_pos[0] = 0.0; });
    std::this_thread::sleep_for(25ms);
    EXPECT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  }
}

TEST_F(DriverServoAndFaultsTest, JointTorqueIsExposedAsEffortInNewtonMetres)
{
  TestRig rig;
  fr_robot_driver::test_support::UrdfOptions opt;
  rig.setup(opt);
  ASSERT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  rig.ctrl->modifyState([](auto & f) {
    f.jt_cur_tor[1] = -0.5;
    f.jt_tgt_tor[1] = -0.25;
    f.jt_cur_tor[5] = 0.125;
  });
  EXPECT_TRUE(waitUntil([&]() {
    rig.cycle();
    return rig.getState("shoulder_lift_joint/effort") == -50.0 &&
           rig.getState("shoulder_lift_joint/effort_target") == -25.0 &&
           rig.getState("wrist_3_joint/effort") == 12.5;
  }));
}

TEST_F(DriverServoAndFaultsTest, StreamingIdlePauseAndStoppingOrder)
{
  TestRig rig;
  fr_robot_driver::test_support::UrdfOptions opt;
  rig.setup(opt);

  ASSERT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  // Unchanged point -> no ServoJ sent when pause_when_idle == true
  for (int i = 0; i < 4; ++i) {
    rig.cycle();
  }
  EXPECT_EQ(rig.ctrl->servoJCalls().size(), 0u);

  // Send 5 points sequentially, waiting for each to arrive.
  for (int i = 1; i <= 5; ++i) {
    rig.setCmd("shoulder_pan_joint/position", i * 1.0 * kDegToRad);
    rig.cycle();
    ASSERT_TRUE(waitUntil([&]() {
      return rig.ctrl->servoJCalls().size() >= static_cast<std::size_t>(i);
    }));
  }
  auto calls = rig.ctrl->servoJCalls();
  ASSERT_EQ(calls.size(), 5u);
  EXPECT_NEAR(calls.back().q_deg[0], 5.0, 1e-5);
  EXPECT_NEAR(calls.back().cmd_t_s, 0.008, 1e-6);

  // Deactivate while Streaming -> 8080 STOP + ServoMoveEnd
  ASSERT_EQ(rig.hw->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->callCount("ServoMoveEnd") == 1u; }));
  const std::size_t stops_streaming = rig.ctrl->stopCount();
  EXPECT_GE(stops_streaming, 1u);

  // Re-activate after feedback arrives at 0 deg; Paused deactivate does NOT send STOP.
  rig.ctrl->modifyState([](auto & f) { f.jt_cur_pos[0] = 0.0; });
  ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  ASSERT_EQ(rig.hw->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->callCount("ServoMoveEnd") == 2u; }));
  EXPECT_EQ(rig.ctrl->stopCount(), stops_streaming);

  // Verify Stopping clears queued points BEFORE issuing STOP and sends no ServoJ after STOP.
  ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  rig.ctrl->setMethodDelay("ServoJ", 40ms);
  const std::size_t before_burst = rig.ctrl->servoJCalls().size();
  for (int i = 1; i <= 10; ++i) {
    rig.setCmd("shoulder_pan_joint/position", i * 1.0 * kDegToRad);
    rig.cycle();
  }
  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->servoJCalls().size() > before_burst; }));
  ASSERT_EQ(rig.hw->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->callCount("ServoMoveEnd") == 3u; }));
  const std::size_t after_stop_count = rig.ctrl->servoJCalls().size();
  EXPECT_GT(rig.ctrl->stopCount(), stops_streaming);
  EXPECT_LT(after_stop_count - before_burst, 10u);
  std::this_thread::sleep_for(30ms);
  EXPECT_EQ(rig.ctrl->servoJCalls().size(), after_stop_count);
}

// STOP does not wait for the ServoJ in flight; a second STOP follows it, because that ServoJ may
// have reached the controller after the first one.
TEST_F(DriverServoAndFaultsTest, StopIsSentWhileServoJIsStillInFlight)
{
  TestRig rig;
  fr_robot_driver::test_support::UrdfOptions opt;
  opt.servoj_timeout_ms = 2000;
  rig.setup(opt);
  ASSERT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  // The fake controller counts a call on arrival and records it in servoJCalls() after the delay.
  rig.ctrl->setMethodDelay("ServoJ", 1000ms);
  rig.setCmd("shoulder_pan_joint/position", 1.0 * kDegToRad);
  rig.cycle();
  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->callCount("ServoJ") == 1u; }));

  ASSERT_EQ(rig.hw->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->stopCount() == 1u; }));
  EXPECT_TRUE(rig.ctrl->servoJCalls().empty()) << "STOP waited for the ServoJ in flight";

  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->callCount("ServoMoveEnd") == 1u; }));
  EXPECT_EQ(rig.ctrl->servoJCalls().size(), 1u);
  EXPECT_EQ(rig.ctrl->stopCount(), 2u);
}

// A STOP without a reply closes TCP 8080; the next session must be able to stop again.
TEST_F(DriverServoAndFaultsTest, ActivationRestoresTheStopChannel)
{
  TestRig rig;
  fr_robot_driver::test_support::UrdfOptions opt;
  opt.stop_timeout_ms = 100;
  rig.setup(opt);
  ASSERT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  const auto stream_and_deactivate = [&](double deg) {
      ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
      const auto servo_calls = rig.ctrl->callCount("ServoJ");
      const auto ends = rig.ctrl->callCount("ServoMoveEnd");
      rig.setCmd("shoulder_pan_joint/position", deg * kDegToRad);
      rig.cycle();
      ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->callCount("ServoJ") > servo_calls; }));
      ASSERT_EQ(rig.hw->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
      ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->callCount("ServoMoveEnd") > ends; }));
    };
  rig.ctrl->setInstantReplyEnabled(false);
  stream_and_deactivate(1.0);
  rig.ctrl->setInstantReplyEnabled(true);

  const auto stops = rig.ctrl->stopCount();
  stream_and_deactivate(2.0);
  EXPECT_GT(rig.ctrl->stopCount(), stops);
}

// A faulted controller has stopped by itself: no STOP.
TEST_F(DriverServoAndFaultsTest, RobotFaultWhileStreamingSendsNoStop)
{
  TestRig rig;
  fr_robot_driver::test_support::UrdfOptions opt;
  opt.servoj_timeout_ms = 2000;
  rig.setup(opt);
  ASSERT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  // Fault while a ServoJ is in flight, so that CommandWorker has not seen it yet.
  rig.ctrl->setMethodDelay("ServoJ", 500ms);
  rig.setCmd("shoulder_pan_joint/position", 1.0 * kDegToRad);
  rig.cycle();
  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->callCount("ServoJ") == 1u; }));
  rig.ctrl->modifyState([](auto & f) { f.main_code = 14; });
  ASSERT_TRUE(waitUntil([&]() {
    rig.hw->read(rig.clock->now(), rclcpp::Duration::from_seconds(0.008));
    return rig.getState("fr_status/fault_class") == 1.0;
  }));
  ASSERT_EQ(
    rig.hw->write(rig.clock->now(), rclcpp::Duration::from_seconds(0.008)),
    hardware_interface::return_type::DEACTIVATE);
  ASSERT_EQ(rig.hw->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->callCount("ServoMoveEnd") == 1u; }));
  EXPECT_EQ(rig.ctrl->stopCount(), 0u);
}

TEST_F(DriverServoAndFaultsTest, RingFullTriggersProtectiveStop)
{
  TestRig rig;
  fr_robot_driver::test_support::UrdfOptions opt;
  opt.servoj_timeout_ms = 2000;
  rig.setup(opt);

  ASSERT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  // Block CommandWorker inside first ServoJ so the 256-slot ring fills up.
  rig.ctrl->setMethodDelay("ServoJ", 1000ms);
  rig.setCmd("shoulder_pan_joint/position", 0.5 * kDegToRad);
  rig.cycle();
  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->callCount("ServoJ") == 1u; }));

  hardware_interface::return_type last_ret = hardware_interface::return_type::OK;
  for (int i = 1; i <= 260; ++i) {
    rig.setCmd("shoulder_pan_joint/position", (1.0 + i * 0.01) * kDegToRad);
    last_ret = rig.hw->write(rig.clock->now(), rclcpp::Duration::from_seconds(0.008));
    if (last_ret == hardware_interface::return_type::DEACTIVATE) {
      break;
    }
  }
  EXPECT_EQ(last_ret, hardware_interface::return_type::DEACTIVATE);
  EXPECT_DOUBLE_EQ(rig.getState("fr_status/fault_class"), 1.0);
  // The protective stop does not wait for the blocked ServoJ either.
  EXPECT_TRUE(waitUntil([&]() { return rig.ctrl->stopCount() == 1u; }));
  EXPECT_TRUE(rig.ctrl->servoJCalls().empty());
}

TEST_F(DriverServoAndFaultsTest, ExpiredRequestBeforeStartingIsNotExecuted)
{
  fr_client_library::FakeController::Options fopt;
  fopt.state_period = 8ms;
  fr_client_library::FakeController ctrl(fopt);
  ctrl.setVersionInfo("FR5-V1-002(V6.0)", "v3.8.4.2", "v3.8.4");
  ctrl.setState(fr_robot_driver::test_support::makeHealthyZeroFrame());

  fr_robot_driver::GripperSlot slot;
  fr_robot_driver::FkChecker fk;
  fr_robot_driver::CommandWorker * cw_ptr = nullptr;
  fr_robot_driver::StateReceiver sr(
    {"127.0.0.1", ctrl.statePort(), 80, false, 1},
    [&]() {
      if (cw_ptr) {
        cw_ptr->wake();
      }
    });
  fr_robot_driver::InstantWorker iw("127.0.0.1", ctrl.instantPort(), 1000ms, 0, rclcpp::get_logger("test"));
  fr_robot_driver::CommandWorker::Options cw_opt;
  cw_opt.ip = "127.0.0.1";
  cw_opt.rpc_port = ctrl.rpcPort();
  cw_opt.expected_model = "fairino5_v6";
  cw_opt.fk_check = false;
  fr_robot_driver::CommandWorker cw(
    cw_opt, rclcpp::get_logger("test_req_exp"), sr, iw, slot, fk);
  cw_ptr = &cw;
  sr.start();
  iw.start();
  cw.start();

  ASSERT_TRUE(cw.configure(2000ms).ok);

  ctrl.setMethodDelay("ResetAllError", 120ms);
  auto fut = std::async(std::launch::async, [&]() { return cw.resetAllError(500ms); });
  ASSERT_TRUE(waitUntil([&]() { return ctrl.callCount("ResetAllError") == 1u; }));

  // Submit ServoMoveStart with 20 ms deadline while worker is busy in ResetAllError.
  const auto expired_res = cw.servoMoveStart(20ms);
  EXPECT_FALSE(expired_res.ok);
  EXPECT_TRUE(fut.get().ok);
  EXPECT_EQ(ctrl.callCount("ServoMoveStart"), 0u);

  // Bug #4 safety net: if caller deadline expires while ServoMoveStart is already in flight
  // and caller calls requestDeactivate(), worker closes the newly opened session immediately.
  ctrl.setMethodDelay("ResetAllError", 0ms);
  ctrl.setMethodDelay("ServoMoveStart", 80ms);
  EXPECT_FALSE(cw.servoMoveStart(25ms).ok);
  cw.requestDeactivate();
  ASSERT_TRUE(waitUntil([&]() { return ctrl.callCount("ServoMoveEnd") >= 1u; }));
  ASSERT_TRUE(cw.waitForNoSession(1000ms));
}

TEST_F(DriverServoAndFaultsTest, StreamingPausesOnlyAfterTheDeadBand)
{
  // Spec: Streaming -> Paused when no new point arrived for 100 ms, whatever cmdT, the push
  // period and the readback are.
  fr_client_library::FakeController::Options fopt;
  fopt.state_period = 8ms;
  fr_client_library::FakeController ctrl(fopt);
  ctrl.setVersionInfo("FR5-V1-002(V6.0)", "v3.8.4.2", "v3.8.4");
  ctrl.setState(fr_robot_driver::test_support::makeHealthyZeroFrame());

  fr_robot_driver::GripperSlot slot;
  fr_robot_driver::FkChecker fk;
  fr_robot_driver::CommandWorker * cw_ptr = nullptr;
  fr_robot_driver::StateReceiver sr(
    {"127.0.0.1", ctrl.statePort(), 80, false, 1},
    [&]() {
      if (cw_ptr) {
        cw_ptr->wake();
      }
    });
  fr_robot_driver::InstantWorker iw("127.0.0.1", ctrl.instantPort(), 1000ms, 0, rclcpp::get_logger("test"));
  fr_robot_driver::CommandWorker::Options cw_opt;
  cw_opt.ip = "127.0.0.1";
  cw_opt.rpc_port = ctrl.rpcPort();
  cw_opt.expected_model = "fairino5_v6";
  cw_opt.fk_check = false;
  fr_robot_driver::CommandWorker cw(
    cw_opt, rclcpp::get_logger("test_dead_band"), sr, iw, slot, fk);
  cw_ptr = &cw;
  sr.start();
  iw.start();
  cw.start();

  ASSERT_TRUE(cw.configure(2000ms).ok);
  ASSERT_TRUE(cw.servoMoveStart(1000ms).ok);
  ASSERT_EQ(cw.state(), fr_robot_driver::CommandWorker::State::Paused);

  // A slow move: a new point every 8 ms, the readback already on it and the firmware queue empty.
  using State = fr_robot_driver::CommandWorker::State;
  std::array<double, 6> q{};
  auto last_point = std::chrono::steady_clock::now();
  for (int i = 1; i <= 25; ++i) {
    q[0] = i * 0.001;
    ctrl.modifyState([&](auto & f) { f.jt_cur_pos[0] = q[0]; });
    last_point = std::chrono::steady_clock::now();
    ASSERT_TRUE(cw.pushPoint(q, true));
    std::this_thread::sleep_for(8ms);
    EXPECT_EQ(cw.state(), State::Streaming) << "point " << i;
  }

  // No more points: Paused once the dead band after the last point has passed.
  ASSERT_TRUE(waitUntil([&]() { return cw.state() == State::Paused; }));
  EXPECT_GE(std::chrono::steady_clock::now() - last_point, 100ms);

  cw.requestDeactivate();
  ASSERT_TRUE(cw.waitForNoSession(1000ms));
}

TEST_F(DriverServoAndFaultsTest, CmdTShorteningCooldownAndPauseWhenIdleFalse)
{
  TestRig rig;
  fr_robot_driver::test_support::UrdfOptions opt;
  opt.pause_when_idle = false;
  opt.cmd_t_cooldown_ms = 500;
  rig.setup(opt);

  ASSERT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  rig.ctrl->modifyState([](auto & f) { f.mc_queue_len = 2; });
  std::this_thread::sleep_for(25ms);

  rig.setCmd("shoulder_pan_joint/position", 1.0 * kDegToRad);
  rig.cycle();
  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->servoJCalls().size() >= 1u; }));

  rig.setCmd("shoulder_pan_joint/position", 2.0 * kDegToRad);
  rig.cycle();
  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->servoJCalls().size() >= 2u; }));

  // Unchanged point with pause_when_idle=false still sends ServoJ.
  rig.cycle();
  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->servoJCalls().size() >= 3u; }));

  auto calls = rig.ctrl->servoJCalls();
  ASSERT_EQ(calls.size(), 3u);
  EXPECT_NEAR(calls[0].cmd_t_s, 0.007, 1e-6);
  EXPECT_NEAR(calls[1].cmd_t_s, 0.008, 1e-6);
  EXPECT_NEAR(calls[2].cmd_t_s, 0.008, 1e-6);
}

TEST_F(DriverServoAndFaultsTest, ActivationPathsAndTransientFaultPropagation)
{
  TestRig rig;
  fr_robot_driver::test_support::UrdfOptions opt;
  opt.rpc_timeout_ms = 120;
  rig.setup(opt);

  ASSERT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  // 1. Fault does not clear within 1 s -> FAILURE (stays Inactive)
  rig.ctrl->modifyState([](auto & f) { f.main_code = 14; });
  ASSERT_TRUE(waitUntil([&]() {
    rig.hw->read(rig.clock->now(), rclcpp::Duration::from_seconds(0.008));
    return rig.getState("fr_status/fault_class") == 1.0;
  }));
  EXPECT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  // 2. Disabled (rbtEnableState == 0) does not clear -> FAILURE
  rig.ctrl->modifyState([](auto & f) {
    f.main_code = 0;
    f.rbtEnableState = 0;
  });
  ASSERT_TRUE(waitUntil([&]() {
    rig.hw->read(rig.clock->now(), rclcpp::Duration::from_seconds(0.008));
    return rig.getState("fr_status/fault_class") == 1.0;
  }));
  EXPECT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  // 3. ResetAllError returns controller error code, but state frame clears within 1 s -> SUCCESS (Bug #3)
  rig.ctrl->modifyState([](auto & f) {
    f.rbtEnableState = 1;
    f.main_code = 14;
  });
  ASSERT_TRUE(waitUntil([&]() {
    rig.hw->read(rig.clock->now(), rclcpp::Duration::from_seconds(0.008));
    return rig.getState("fr_status/fault_class") == 1.0;
  }));
  rig.ctrl->setMethodError("ResetAllError", 14);
  const std::size_t reset_before = rig.ctrl->callCount("ResetAllError");
  std::thread clear_on_reset([&]() {
    ASSERT_TRUE(waitUntil([&]() {
      return rig.ctrl->callCount("ResetAllError") > reset_before;
    }));
    rig.ctrl->modifyState([](auto & f) { f.main_code = 0; });
  });
  EXPECT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  clear_on_reset.join();
  rig.ctrl->clearMethodError("ResetAllError");

  // 4. Transient fault seen only by CommandWorker -> write() still returns DEACTIVATE (Bug #2)
  const std::size_t end_before = rig.ctrl->callCount("ServoMoveEnd");
  rig.ctrl->modifyState([](auto & f) { f.safety_stop0_state = 1; });
  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->callCount("ServoMoveEnd") > end_before; }));
  rig.ctrl->modifyState([](auto & f) { f.safety_stop0_state = 0; });
  ASSERT_TRUE(waitUntil([&]() {
    rig.hw->read(rig.clock->now(), rclcpp::Duration::from_seconds(0.008));
    return rig.getState("fr_status/fault_class") == 0.0;
  }));
  EXPECT_EQ(
    rig.hw->write(rig.clock->now(), rclcpp::Duration::from_seconds(0.008)),
    hardware_interface::return_type::DEACTIVATE);
  EXPECT_EQ(rig.hw->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  // 5. FK mismatch during activate -> FAILURE
  rig.ctrl->modifyState([](auto & f) { f.flange_cur_pos[0] = 0.0; });
  std::this_thread::sleep_for(25ms);
  EXPECT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  rig.ctrl->modifyState([](auto & f) { f.flange_cur_pos[0] = -820.01; });
  std::this_thread::sleep_for(25ms);

  // 6. ServoMoveStart fails/times out -> activate returns FAILURE, next activate succeeds.
  rig.ctrl->setMethodDelay("ServoMoveStart", 200ms);
  EXPECT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  rig.ctrl->setMethodDelay("ServoMoveStart", 0ms);
  EXPECT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  // 7. Estop (fault_class 2) rejects activate
  rig.ctrl->modifyState([](auto & f) { f.EmergencyStop = 1; });
  ASSERT_TRUE(waitUntil([&]() {
    rig.hw->read(rig.clock->now(), rclcpp::Duration::from_seconds(0.008));
    return rig.getState("fr_status/fault_class") == 2.0;
  }));
  EXPECT_EQ(
    rig.hw->write(rig.clock->now(), rclcpp::Duration::from_seconds(0.008)),
    hardware_interface::return_type::DEACTIVATE);
  EXPECT_EQ(rig.hw->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  // 8. waitForNoSession 3 s timeout -> activate rejects
  rig.ctrl->modifyState([](auto & f) { f.EmergencyStop = 0; });
  ASSERT_TRUE(waitUntil([&]() {
    rig.hw->read(rig.clock->now(), rclcpp::Duration::from_seconds(0.008));
    return rig.getState("fr_status/fault_class") == 0.0;
  }));
  ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  rig.ctrl->setMethodDelay("ServoMoveEnd", 3200ms);
  ASSERT_EQ(rig.hw->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
}

TEST_F(DriverServoAndFaultsTest, DeactivateFollowedImmediatelyByCleanupSucceeds)
{
  TestRig rig;
  fr_robot_driver::test_support::UrdfOptions opt;
  rig.setup(opt);

  ASSERT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  rig.setCmd("shoulder_pan_joint/position", 2.0 * kDegToRad);
  rig.cycle();
  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->servoJCalls().size() >= 1u; }));

  ASSERT_EQ(rig.hw->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(rig.hw->cleanup().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->callCount("ServoMoveEnd") >= 1u; }));

  // Verify worker reached Offline and can configure again.
  ASSERT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
}

TEST_F(DriverServoAndFaultsTest, LinkLossReturnsErrorFromReadAndRecoversEndToEnd)
{
  TestRig rig;
  fr_robot_driver::test_support::UrdfOptions opt;
  opt.reconnect_interval_ms = 50;
  rig.setup(opt, 0ms);  // Manual frame pushing for deterministic link-down/up

  struct PusherGuard
  {
    std::atomic<bool> stop{false};
    std::atomic<bool> enabled{true};
    std::thread th;
    ~PusherGuard()
    {
      stop.store(true);
      if (th.joinable()) {
        th.join();
      }
    }
  } pusher;
  pusher.th = std::thread([&]() {
    while (!pusher.stop.load()) {
      if (pusher.enabled.load()) {
        rig.ctrl->pushStateFrame();
      }
      std::this_thread::sleep_for(8ms);
    }
  });

  ASSERT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  const std::size_t rpc_conns_before = rig.ctrl->rpcConnectionCount();
  ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  rig.setCmd("shoulder_pan_joint/position", 1.5 * kDegToRad);
  rig.cycle();
  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->servoJCalls().size() == 1u; }));

  // Drop 20004 stream: no STOP / ServoMoveEnd should be issued on link loss.
  pusher.enabled.store(false);
  rig.ctrl->disconnectStateClients();
  ASSERT_TRUE(waitUntil([&]() {
    return rig.hw->read(rig.clock->now(), rclcpp::Duration::from_seconds(0.008)) ==
           hardware_interface::return_type::ERROR;
  }));
  EXPECT_EQ(rig.hw->get_lifecycle_id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);
  EXPECT_EQ(rig.ctrl->stopCount(), 0u);
  EXPECT_EQ(rig.ctrl->callCount("ServoMoveEnd"), 0u);

  // Resume 20004 frames -> reconnect -> configure -> activate -> ServoJ works again!
  pusher.enabled.store(true);
  ASSERT_TRUE(waitUntil([&]() {
    return rig.hw->configure().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE;
  }));
  EXPECT_GT(rig.ctrl->rpcConnectionCount(), rpc_conns_before);
  ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  rig.setCmd("shoulder_pan_joint/position", 2.5 * kDegToRad);
  rig.cycle();
  ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->servoJCalls().size() == 2u; }));
}

}  // namespace
