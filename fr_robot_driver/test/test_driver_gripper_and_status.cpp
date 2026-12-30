#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <vector>

#include "control_msgs/action/parallel_gripper_command.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "fake_controller.hpp"
#include "fr_robot_driver/fr_robot_hardware_interface.hpp"
#include "hardware_interface/component_parser.hpp"
#include "hardware_interface/hardware_component.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "test_urdf_helper.hpp"

using namespace std::chrono_literals;
using fr_robot_driver::test_support::waitUntil;

namespace
{
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
using GripperAction = control_msgs::action::ParallelGripperCommand;

struct GripperRig
{
  std::string ns;  // "" or "/<namespace>"
  std::unique_ptr<fr_client_library::FakeController> ctrl;
  std::shared_ptr<rclcpp::executors::MultiThreadedExecutor> executor;
  std::thread spin_thread;
  rclcpp::Node::SharedPtr client_node;
  std::unique_ptr<hardware_interface::HardwareComponent> hw;
  std::unordered_map<std::string, hardware_interface::StateInterface::ConstSharedPtr> states;
  std::unordered_map<std::string, hardware_interface::CommandInterface::SharedPtr> cmds;
  rclcpp::Clock::SharedPtr clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);

  std::mutex status_mu;
  std::vector<diagnostic_msgs::msg::DiagnosticStatus> statuses;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr status_sub;

  void setup(
    fr_robot_driver::test_support::UrdfOptions opt,
    std::chrono::milliseconds state_period = 8ms)
  {
    fr_client_library::FakeController::Options fopt;
    fopt.state_period = state_period;
    ctrl = std::make_unique<fr_client_library::FakeController>(fopt);
    ctrl->setVersionInfo("FR5-V1-002(V6.0)", "v3.8.4.2", "v3.8.4");
    ctrl->setState(fr_robot_driver::test_support::makeHealthyZeroFrame());

    ns = opt.ns.empty() ? "" : "/" + opt.ns;
    opt.has_gripper = true;
    opt.state_port = ctrl->statePort();
    opt.rpc_port = ctrl->rpcPort();
    opt.instant_port = ctrl->instantPort();

    const std::string urdf = fr_robot_driver::test_support::makeFairino5Urdf(opt);
    const auto infos = hardware_interface::parse_control_resources_from_urdf(urdf);
    ASSERT_EQ(infos.size(), 1u);

    executor = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(
      rclcpp::ExecutorOptions(), 4);
    client_node = std::make_shared<rclcpp::Node>("test_gripper_client");
    executor->add_node(client_node);

    status_sub = client_node->create_subscription<diagnostic_msgs::msg::DiagnosticStatus>(
      ns + "/fr_robot_hw/status", rclcpp::QoS(10).transient_local(),
      [this](diagnostic_msgs::msg::DiagnosticStatus::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(status_mu);
        statuses.push_back(*msg);
      });

    hw = std::make_unique<hardware_interface::HardwareComponent>(
      std::make_unique<fr_robot_driver::FrRobotHardwareInterface>());
    hardware_interface::HardwareComponentParams params;
    params.hardware_info = infos[0];
    params.clock = clock;
    params.logger = rclcpp::get_logger("test_gripper_hw");
    params.executor = executor;
    ASSERT_EQ(
      hw->initialize(params).id(), lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED);

    for (const auto & s : hw->export_state_interfaces()) {
      states[s->get_name()] = s;
    }
    for (const auto & c : hw->export_command_interfaces()) {
      cmds[c->get_name()] = c;
    }

    spin_thread = std::thread([this]() { executor->spin(); });
  }

  ~GripperRig()
  {
    // Stop executor and join spin thread BEFORE destroying hw/client_node.
    if (executor) {
      executor->cancel();
    }
    if (spin_thread.joinable()) {
      spin_thread.join();
    }
    hw.reset();
    status_sub.reset();
    client_node.reset();
    executor.reset();
    ctrl.reset();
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

  std_srvs::srv::Trigger::Response callActivateGripper()
  {
    auto cli = client_node->create_client<std_srvs::srv::Trigger>(
      ns + "/fr_robot_hw/gripper/activate");
    EXPECT_TRUE(cli->wait_for_service(2s));
    auto fut = cli->async_send_request(std::make_shared<std_srvs::srv::Trigger::Request>());
    EXPECT_EQ(fut.wait_for(5s), std::future_status::ready);
    return *fut.get();
  }
};

class DriverGripperAndStatusTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }
};

TEST_F(DriverGripperAndStatusTest, StatusTopicKeysAndGripperActivateService)
{
  GripperRig rig;
  fr_robot_driver::test_support::UrdfOptions opt;
  rig.setup(opt);

  ASSERT_TRUE(waitUntil([&]() {
    std::lock_guard<std::mutex> lock(rig.status_mu);
    if (rig.statuses.empty()) {
      return false;
    }
    for (const auto & kv : rig.statuses.back().values) {
      if (kv.key == "link" && kv.value == "up") {
        return true;
      }
    }
    return false;
  }));

  {
    std::lock_guard<std::mutex> lock(rig.status_mu);
    const auto & st = rig.statuses.back();
    EXPECT_EQ(st.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
    EXPECT_EQ(st.hardware_id, "127.0.0.1");
    std::vector<std::string> keys;
    for (const auto & kv : st.values) {
      keys.push_back(kv.key);
    }
    const std::vector<std::string> expected_keys{
      "fault_class", "main_code", "sub_code", "enabled", "estop", "linked_estop",
      "safety_stop0", "safety_stop1", "hardware_state", "link", "servo_stream", "arm_commands",
      "gripper_active", "gripper_fault", "gripper_motion_done", "gripper_position_source",
      "gripper_busy", "gripper_command_failures",
      "servo_queue_len", "gripper_position", "last_frame_age_ms", "since", "previous",
    };
    EXPECT_EQ(keys, expected_keys);
  }

  // Unconfigured activate rejected
  EXPECT_FALSE(rig.callActivateGripper().success);

  ASSERT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);

  // Moving arm rejects activate
  rig.ctrl->modifyState([](auto & f) { f.actual_qd[0] = 2.0; });
  std::this_thread::sleep_for(25ms);
  EXPECT_FALSE(rig.callActivateGripper().success);
  rig.ctrl->modifyState([](auto & f) { f.actual_qd[0] = 0.0; });
  std::this_thread::sleep_for(25ms);

  // Gripper fault does NOT reject activate (even when gripper_active bit is set)
  rig.ctrl->modifyState([](auto & f) {
    f.gripper_active = 1;
    f.gripper_fault = 5;
  });
  std::this_thread::sleep_for(25ms);

  std::thread act_simulator([&]() {
    ASSERT_TRUE(waitUntil([&]() { return !rig.ctrl->actGripperCalls().empty(); }));
    rig.ctrl->modifyState([](auto & f) {
      f.gripper_active = 1;
      f.gripper_fault = 0;
    });
  });

  const auto act_res = rig.callActivateGripper();
  act_simulator.join();
  EXPECT_TRUE(act_res.success) << act_res.message;
}

TEST_F(DriverGripperAndStatusTest, GripperMoveSuccessStallPreemptionCancelAndProtectiveStop)
{
  GripperRig rig;
  fr_robot_driver::test_support::UrdfOptions opt;
  opt.gripper_stable_ms = 60;
  rig.setup(opt);

  rig.ctrl->modifyState([](auto & f) {
    f.gripper_active = 1;
    f.gripper_position = 100;
    f.gripper_motiondone = 1;
  });
  std::this_thread::sleep_for(25ms);

  ASSERT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  auto ac = rclcpp_action::create_client<GripperAction>(
    rig.client_node, "/gripper_controller/gripper_cmd");
  ASSERT_TRUE(ac->wait_for_action_server(2s));

  std::atomic<bool> rt_run{true};
  std::atomic<bool> move_arm{false};
  std::atomic<bool> jitter_arm{false};
  std::thread rt_thread([&]() {
    double pos = 0.0;
    int n = 0;
    while (rt_run.load()) {
      if (move_arm.load()) {
        pos += 0.5 * kDegToRad;
        rig.setCmd("shoulder_pan_joint/position", pos);
      } else if (jitter_arm.load()) {
        // what the trajectory controller does when it accepts a goal at speed_scaling 0
        rig.setCmd("shoulder_pan_joint/position", pos + ((n++ % 2) ? 1e-6 : 0.0) * kDegToRad);
      }
      rig.cycle();
      std::this_thread::sleep_for(8ms);
    }
  });

  // 1. Send goal (0.02 m = 50%, effort 70 N = 50%), simulate 0 -> 2 (stalled)
  {
    GripperAction::Goal g;
    g.command.position = {0.02};
    g.command.effort = {70.0};
    auto gh = ac->async_send_goal(g).get();
    ASSERT_NE(gh, nullptr);

    ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->moveGripperCalls().size() >= 1u; }));
    EXPECT_EQ(rig.ctrl->moveGripperCalls()[0].pos_pct, 50);
    EXPECT_EQ(rig.ctrl->moveGripperCalls()[0].force_pct, 50);
    EXPECT_EQ(rig.ctrl->moveGripperCalls()[0].vel_pct, 50);
    EXPECT_EQ(rig.ctrl->moveGripperCalls()[0].block, 1);
    EXPECT_DOUBLE_EQ(rig.getState("speed_scaling/speed_scaling_factor"), 0.0);

    rig.ctrl->modifyState([](auto & f) {
      f.gripper_motiondone = 0;
      f.gripper_position = 0;
    });
    std::this_thread::sleep_for(25ms);
    rig.ctrl->modifyState([](auto & f) {
      f.gripper_motiondone = 2;
      f.gripper_position = 50;
    });

    auto res_fut = ac->async_get_result(gh);
    ASSERT_EQ(res_fut.wait_for(3s), std::future_status::ready);
    auto res = res_fut.get();
    EXPECT_EQ(res.code, rclcpp_action::ResultCode::SUCCEEDED);
    EXPECT_TRUE(res.result->stalled);
    EXPECT_FALSE(res.result->reached_goal);
    EXPECT_NEAR(res.result->state.position[0], 0.02, 1e-6);
  }

  ASSERT_TRUE(waitUntil([&]() {
    return rig.getState("speed_scaling/speed_scaling_factor") > 0.5;
  }));

  // 2. Preemption: send goal A, while A is running send goal B -> A ABORTED, B executes and SUCCEEDS
  //    Also verify empty effort defaults to 20%, and non-zero target waits for non-zero position.
  {
    GripperAction::Goal ga;
    ga.command.position = {0.04};
    auto gh_a = ac->async_send_goal(ga).get();
    ASSERT_NE(gh_a, nullptr);
    ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->moveGripperCalls().size() >= 2u; }));
    EXPECT_EQ(rig.ctrl->moveGripperCalls()[1].force_pct, 20);
    rig.ctrl->modifyState([](auto & f) {
      f.gripper_motiondone = 0;
      f.gripper_position = 0;
    });
    std::this_thread::sleep_for(25ms);

    GripperAction::Goal gb;
    gb.command.position = {0.02};
    auto gh_b = ac->async_send_goal(gb).get();
    ASSERT_NE(gh_b, nullptr);

    auto res_a = ac->async_get_result(gh_a);
    ASSERT_EQ(res_a.wait_for(2s), std::future_status::ready);
    EXPECT_EQ(res_a.get().code, rclcpp_action::ResultCode::ABORTED);

    // Finish A physically
    rig.ctrl->modifyState([](auto & f) {
      f.gripper_motiondone = 1;
      f.gripper_position = 100;
    });
    ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->moveGripperCalls().size() >= 3u; }));
    EXPECT_EQ(rig.ctrl->moveGripperCalls()[2].pos_pct, 50);

    // Non-zero target (50%): done=0 then done=1 with pos=0 held > 100ms must NOT complete yet!
    rig.ctrl->modifyState([](auto & f) {
      f.gripper_motiondone = 0;
      f.gripper_position = 0;
    });
    std::this_thread::sleep_for(25ms);
    rig.ctrl->modifyState([](auto & f) {
      f.gripper_motiondone = 1;
      f.gripper_position = 0;
    });
    auto res_b = ac->async_get_result(gh_b);
    EXPECT_EQ(res_b.wait_for(120ms), std::future_status::timeout);

    // Once non-zero position arrives -> completes as SUCCEEDED.
    rig.ctrl->modifyState([](auto & f) {
      f.gripper_motiondone = 1;
      f.gripper_position = 50;
    });
    ASSERT_EQ(res_b.wait_for(3s), std::future_status::ready);
    EXPECT_EQ(res_b.get().code, rclcpp_action::ResultCode::SUCCEEDED);
    EXPECT_TRUE(res_b.get().result->reached_goal);
  }

  // 3. Cancel in-flight goal -> CANCELED immediately, physical motion completes;
  //    arm moving during confirmed motion triggers protective stop.
  {
    GripperAction::Goal gc;
    gc.command.position = {0.04};
    auto gh_c = ac->async_send_goal(gc).get();
    ASSERT_NE(gh_c, nullptr);
    ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->moveGripperCalls().size() >= 4u; }));
    ASSERT_EQ(ac->async_cancel_goal(gh_c).wait_for(2s), std::future_status::ready);
    auto res_c = ac->async_get_result(gh_c);
    ASSERT_EQ(res_c.wait_for(2s), std::future_status::ready);
    EXPECT_EQ(res_c.get().code, rclcpp_action::ResultCode::CANCELED);

    // Float noise of the command while the gripper moves is not an arm motion.
    jitter_arm.store(true);
    std::this_thread::sleep_for(100ms);
    jitter_arm.store(false);
    EXPECT_DOUBLE_EQ(rig.getState("fr_status/fault_class"), 0.0);

    move_arm.store(true);
    ASSERT_TRUE(waitUntil([&]() { return rig.getState("fr_status/fault_class") == 1.0; }));
    move_arm.store(false);

    rig.ctrl->modifyState([](auto & f) {
      f.gripper_motiondone = 0;
      f.gripper_position = 0;
    });
    std::this_thread::sleep_for(25ms);
    rig.ctrl->modifyState([](auto & f) {
      f.gripper_motiondone = 1;
      f.gripper_position = 100;
    });
  }

  rt_run.store(false);
  rt_thread.join();
}

// An unanswered ActGripper may still be opening the gripper: the arm is held until the state frames
// report the activation.
TEST_F(DriverGripperAndStatusTest, UnansweredActGripperHoldsArmUntilFramesReportActivation)
{
  GripperRig rig;
  fr_robot_driver::test_support::UrdfOptions opt;
  opt.rpc_timeout_ms = 100;
  opt.act_gripper_timeout_ms = 2000;
  rig.setup(opt);

  ASSERT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  std::atomic<bool> rt_run{true};
  std::thread rt_thread([&]() {
    while (rt_run.load()) {
      rig.cycle();
      std::this_thread::sleep_for(8ms);
    }
  });

  rig.ctrl->setMethodDelay("ActGripper", 300ms);
  auto act = std::async(std::launch::async, [&]() { return rig.callActivateGripper(); });
  EXPECT_TRUE(waitUntil([&]() { return rig.ctrl->callCount("ActGripper") == 1u; }));

  // Well past the 100 ms call timeout: no result yet, arm still held.
  EXPECT_EQ(act.wait_for(400ms), std::future_status::timeout);
  EXPECT_DOUBLE_EQ(rig.getState("speed_scaling/speed_scaling_factor"), 0.0);

  rig.ctrl->modifyState([](auto & f) { f.gripper_active = 1; });
  const auto res = act.get();
  EXPECT_TRUE(res.success) << res.message;
  EXPECT_TRUE(waitUntil([&]() {
    return rig.getState("speed_scaling/speed_scaling_factor") == 1.0;
  }));

  rt_run.store(false);
  rt_thread.join();
}

TEST_F(DriverGripperAndStatusTest, GripperErrorTimeoutAndCancelPending)
{
  GripperRig rig;
  fr_robot_driver::test_support::UrdfOptions opt;
  opt.gripper_stable_ms = 50;
  opt.move_gripper_timeout_ms = 200;
  rig.setup(opt);

  rig.ctrl->modifyState([](auto & f) {
    f.gripper_active = 1;
    f.gripper_position = 100;
    f.gripper_motiondone = 1;
  });
  std::this_thread::sleep_for(25ms);

  ASSERT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  auto ac = rclcpp_action::create_client<GripperAction>(
    rig.client_node, "/gripper_controller/gripper_cmd");
  ASSERT_TRUE(ac->wait_for_action_server(2s));

  // 1. GripperPending aborts on arm move before confirmation, then confirms once arm stops,
  //    and flag 3 finishes as ABORTED.
  {
    GripperAction::Goal g;
    g.command.position = {0.02};
    auto gh = ac->async_send_goal(g).get();
    ASSERT_NE(gh, nullptr);

    ASSERT_TRUE(waitUntil([&]() {
      rig.hw->read(rig.clock->now(), rclcpp::Duration::from_seconds(0.008));
      return rig.getState("speed_scaling/speed_scaling_factor") == 0.0;
    }));

    rig.setCmd("shoulder_pan_joint/position", 1.0 * kDegToRad);
    rig.hw->write(rig.clock->now(), rclcpp::Duration::from_seconds(0.008));
    ASSERT_TRUE(waitUntil([&]() { return rig.ctrl->servoJCalls().size() == 1u; }));
    EXPECT_EQ(rig.ctrl->moveGripperCalls().size(), 0u);

    // Cancel pending goal while arm is still Streaming -> CANCELED and never executed.
    GripperAction::Goal g_cancel;
    g_cancel.command.position = {0.01};
    // Note: sending g_cancel preempts `gh` and queues `g_cancel` while arm is Streaming.
    auto gh_cancel = ac->async_send_goal(g_cancel).get();
    ASSERT_NE(gh_cancel, nullptr);
    EXPECT_EQ(ac->async_get_result(gh).get().code, rclcpp_action::ResultCode::ABORTED);
    ASSERT_EQ(ac->async_cancel_goal(gh_cancel).wait_for(2s), std::future_status::ready);
    EXPECT_EQ(ac->async_get_result(gh_cancel).get().code, rclcpp_action::ResultCode::CANCELED);
    EXPECT_EQ(rig.ctrl->moveGripperCalls().size(), 0u);

    // Arm settles -> send goal for flag 3 ABORTED check.
    rig.ctrl->modifyState([](auto & f) { f.jt_cur_pos[0] = 1.0; });
    std::this_thread::sleep_for(25ms);
    auto gh3 = ac->async_send_goal(g).get();
    ASSERT_NE(gh3, nullptr);
    ASSERT_TRUE(waitUntil([&]() {
      rig.cycle();
      return rig.ctrl->moveGripperCalls().size() >= 1u;
    }));
    rig.ctrl->modifyState([](auto & f) {
      f.gripper_motiondone = 0;
      f.gripper_position = 0;
    });
    std::this_thread::sleep_for(25ms);
    rig.ctrl->modifyState([](auto & f) {
      f.gripper_motiondone = 3;
      f.gripper_position = 50;
    });
    EXPECT_EQ(ac->async_get_result(gh3).get().code, rclcpp_action::ResultCode::ABORTED);
  }

  ASSERT_TRUE(waitUntil([&]() {
    rig.cycle();
    return rig.getState("speed_scaling/speed_scaling_factor") > 0.5;
  }));

  // 2. Controller error code on MoveGripper -> ABORTED
  {
    rig.ctrl->setMethodError("MoveGripper", 14);
    GripperAction::Goal g;
    g.command.position = {0.02};
    auto gh = ac->async_send_goal(g).get();
    ASSERT_NE(gh, nullptr);
    ASSERT_TRUE(waitUntil([&]() {
      rig.cycle();
      return rig.ctrl->moveGripperCalls().size() >= 2u;
    }));
    EXPECT_EQ(ac->async_get_result(gh).get().code, rclcpp_action::ResultCode::ABORTED);
    rig.ctrl->clearMethodError("MoveGripper");
  }

  ASSERT_TRUE(waitUntil([&]() {
    rig.cycle();
    return rig.getState("speed_scaling/speed_scaling_factor") > 0.5;
  }));

  // 3. MoveGripper timeout (200 ms) -> ABORTED
  {
    GripperAction::Goal g;
    g.command.position = {0.02};
    auto gh = ac->async_send_goal(g).get();
    ASSERT_NE(gh, nullptr);
    ASSERT_TRUE(waitUntil([&]() {
      rig.cycle();
      return rig.ctrl->moveGripperCalls().size() >= 3u;
    }));
    EXPECT_EQ(ac->async_get_result(gh).get().code, rclcpp_action::ResultCode::ABORTED);
  }

}

TEST_F(DriverGripperAndStatusTest, ReactivateAbortsPendingGoalAndLinkLossDuringGripperAborts)
{
  GripperRig rig;
  fr_robot_driver::test_support::UrdfOptions opt;
  opt.reconnect_interval_ms = 60;
  opt.gripper_stable_ms = 50;
  rig.setup(opt, 0ms);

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

  rig.ctrl->modifyState([](auto & f) {
    f.gripper_active = 1;
    f.gripper_position = 100;
    f.gripper_motiondone = 1;
  });
  std::this_thread::sleep_for(25ms);

  ASSERT_EQ(rig.hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  ASSERT_EQ(rig.hw->activate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);

  auto ac = rclcpp_action::create_client<GripperAction>(
    rig.client_node, "/gripper_controller/gripper_cmd");
  ASSERT_TRUE(ac->wait_for_action_server(2s));

  // 1. Reactivate gripper while a pending goal exists -> pending goal ABORTED
  {
    GripperAction::Goal g;
    g.command.position = {0.02};
    auto gh = ac->async_send_goal(g).get();
    ASSERT_NE(gh, nullptr);
    auto res_fut = ac->async_get_result(gh);

    // Fault gripper so ~/gripper/activate is permitted (arm idle) while goal is pending.
    rig.ctrl->modifyState([](auto & f) { f.gripper_fault = 5; });
    ASSERT_TRUE(waitUntil([&]() {
      return res_fut.wait_for(0ms) == std::future_status::ready;
    }));
    EXPECT_EQ(res_fut.get().code, rclcpp_action::ResultCode::ABORTED);

    // Run RT cycle briefly so GripperPending clears and ~/gripper/activate confirms cleanly.
    std::atomic<bool> run_rt{true};
    std::thread rt_helper([&]() {
      while (run_rt.load()) {
        rig.cycle();
        std::this_thread::sleep_for(8ms);
      }
    });
    std::thread act_sim([&]() {
      ASSERT_TRUE(waitUntil([&]() { return !rig.ctrl->actGripperCalls().empty(); }));
      rig.ctrl->modifyState([](auto & f) {
        f.gripper_active = 1;
        f.gripper_fault = 0;
      });
    });
    const auto act_res = rig.callActivateGripper();
    act_sim.join();
    run_rt.store(false);
    rt_helper.join();
    EXPECT_TRUE(act_res.success) << act_res.message;
  }

  // Restore active gripper and test link loss during MoveGripper
  rig.ctrl->modifyState([](auto & f) { f.gripper_active = 1; });
  std::this_thread::sleep_for(25ms);
  {
    GripperAction::Goal g;
    g.command.position = {0.02};
    auto gh = ac->async_send_goal(g).get();
    ASSERT_NE(gh, nullptr);
    ASSERT_TRUE(waitUntil([&]() {
      rig.cycle();
      return rig.ctrl->moveGripperCalls().size() >= 1u;
    }));

    pusher.enabled.store(false);
    rig.ctrl->disconnectStateClients();
    EXPECT_EQ(ac->async_get_result(gh).get().code, rclcpp_action::ResultCode::ABORTED);
    ASSERT_TRUE(waitUntil([&]() {
      return rig.hw->read(rig.clock->now(), rclcpp::Duration::from_seconds(0.008)) ==
             hardware_interface::return_type::ERROR;
    }));
  }
}

}  // namespace

namespace
{
/// Two machines that share the emergency stop, each with its own control loop.
struct LinkedRig : GripperRig
{
  std::atomic<bool> run{false};
  std::atomic<bool> move_arm{false};
  std::thread control_loop;

  void start(const std::string & name, const std::string & peer)
  {
    fr_robot_driver::test_support::UrdfOptions opt;
    opt.ns = name;
    opt.emergency_peers = "/" + peer + "/fr_robot_hw/emergency_stop";
    opt.servoj_timeout_ms = 2000;
    setup(opt);
    ctrl->modifyState([](auto & f) {
      f.gripper_active = 1;
      f.gripper_position = 50;
      f.gripper_motiondone = 1;
    });
    ASSERT_EQ(hw->configure().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    run = true;
    control_loop = std::thread([this]() {
          double pos = 0.0;
          while (run) {
            if (move_arm) {
              pos += 0.1 * kDegToRad;
              setCmd("shoulder_pan_joint/position", pos);
            }
            const auto now = clock->now();
            const auto period = rclcpp::Duration::from_seconds(0.008);
            hw->read(now, period);
            // As ros2_control's ResourceManager::write() does
            if (hw->write(now, period) == hardware_interface::return_type::DEACTIVATE) {
              hw->deactivate();
            }
            std::this_thread::sleep_for(8ms);
          }
        });
  }

  ~LinkedRig()
  {
    run = false;
    if (control_loop.joinable()) {
      control_loop.join();
    }
  }

  bool activate()
  {
    return hw->activate().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
  }

  bool waitInactive(std::chrono::milliseconds timeout = 1000ms)
  {
    return waitFor(lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE, timeout);
  }

  bool waitFor(uint8_t lifecycle_id, std::chrono::milliseconds timeout = 1000ms)
  {
    return waitUntil([&]() {return hw->get_lifecycle_id() == lifecycle_id;}, timeout);
  }

  bool acceptsGripperGoal()
  {
    auto client = rclcpp_action::create_client<GripperAction>(
      client_node, ns + "/gripper_controller/gripper_cmd");
    EXPECT_TRUE(client->wait_for_action_server(2s));
    GripperAction::Goal goal;
    goal.command.position = {0.03};
    return client->async_send_goal(goal).get() != nullptr;
  }
};
}  // namespace

class LinkedEmergencyStopTest : public DriverGripperAndStatusTest
{
protected:
  void SetUp() override
  {
    left.start("left", "right");
    right = std::make_unique<LinkedRig>();
    right->start("right", "left");
    ASSERT_TRUE(waitUntil([this]() {return left.activate();}, 3000ms, 50ms));
    ASSERT_TRUE(waitUntil([this]() {return right->activate();}, 3000ms, 50ms));
  }

  LinkedRig left;
  std::unique_ptr<LinkedRig> right;
};

TEST_F(LinkedEmergencyStopTest, EmergencyStopOfOneMachineStopsAllCommandsOfTheOther)
{
  left.move_arm = true;
  ASSERT_TRUE(waitUntil([this]() {return left.ctrl->callCount("ServoJ") > 20;}));

  right->ctrl->modifyState([](auto & f) {f.EmergencyStop = 1;});
  ASSERT_TRUE(left.waitInactive());
  EXPECT_TRUE(waitUntil([this]() {return left.ctrl->stopCount() >= 1;}));
  EXPECT_DOUBLE_EQ(left.getState("fr_status/fault_class"), 0.0);   // nothing wrong with this machine
  std::this_thread::sleep_for(100ms);
  const auto servo_calls = left.ctrl->callCount("ServoJ");

  // Neither arm nor gripper takes a command, whoever asks
  EXPECT_FALSE(left.activate());
  EXPECT_FALSE(left.acceptsGripperGoal());
  left.ctrl->modifyState([](auto & f) {f.gripper_active = 0;});
  std::this_thread::sleep_for(50ms);
  const auto response = left.callActivateGripper();
  EXPECT_FALSE(response.success);
  EXPECT_NE(response.message.find("emergency stop"), std::string::npos) << response.message;
  EXPECT_EQ(left.ctrl->callCount("ServoJ"), servo_calls);
  EXPECT_TRUE(left.ctrl->moveGripperCalls().empty());
  EXPECT_TRUE(left.ctrl->actGripperCalls().empty());

  // Released: nothing resumes by itself, the operator activates each machine, in any order
  left.move_arm = false;
  right->ctrl->modifyState([](auto & f) {f.EmergencyStop = 0;});
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(left.hw->get_lifecycle_id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  EXPECT_TRUE(left.activate());
  EXPECT_TRUE(right->activate());
}

TEST_F(LinkedEmergencyStopTest, StopDoesNotWaitForTheServoJInFlight)
{
  // The fake controller counts a call on arrival and records it in servoJCalls() after the delay.
  left.ctrl->setMethodDelay("ServoJ", 1000ms);
  left.move_arm = true;
  ASSERT_TRUE(waitUntil([this]() {return left.ctrl->callCount("ServoJ") == 1;}));
  right->ctrl->modifyState([](auto & f) {f.EmergencyStop = 1;});
  EXPECT_TRUE(waitUntil([this]() {return left.ctrl->stopCount() >= 1;}));
  EXPECT_TRUE(left.ctrl->servoJCalls().empty()) << "STOP waited for the ServoJ in flight";
}

TEST_F(LinkedEmergencyStopTest, EmergencyDuringActivationRejectsIt)
{
  left.run = false;
  left.control_loop.join();
  ASSERT_EQ(left.hw->deactivate().id(), lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
  const auto resets = left.ctrl->callCount("ResetAllError");
  const auto starts = left.ctrl->callCount("ServoMoveStart");
  left.ctrl->setMethodDelay("ResetAllError", 400ms);
  std::thread estop([&]() {
      EXPECT_TRUE(waitUntil([&]() {return left.ctrl->callCount("ResetAllError") > resets;}));
      right->ctrl->modifyState([](auto & f) {f.EmergencyStop = 1;});
    });
  EXPECT_FALSE(left.activate());
  estop.join();
  EXPECT_EQ(left.ctrl->callCount("ServoMoveStart"), starts);
}

TEST_F(LinkedEmergencyStopTest, OrdinaryFaultStaysLocal)
{
  right->ctrl->modifyState([](auto & f) {f.main_code = 1; f.collisionState = 1;});
  ASSERT_TRUE(right->waitInactive());
  std::this_thread::sleep_for(400ms);
  EXPECT_EQ(left.hw->get_lifecycle_id(), lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  EXPECT_DOUBLE_EQ(left.getState("fr_status/fault_class"), 0.0);
}

TEST_F(LinkedEmergencyStopTest, PowerCutIsAnEmergencyUntilThatMachineIsConfiguredAgain)
{
  // What the emergency stop does on this hardware: the control box is gone from the network
  right->ctrl->disconnectStateClients();
  ASSERT_TRUE(left.waitInactive());
  // The box is back (the driver reconnects), but nobody has recovered that machine yet
  std::this_thread::sleep_for(400ms);
  EXPECT_FALSE(left.activate());
  ASSERT_TRUE(waitUntil([this]() {
      return right->hw->configure().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE;
    }));
  EXPECT_TRUE(waitUntil([this]() {return left.activate();}, 1000ms, 50ms));
}

// The shared external emergency stop: each machine has its own lost link and the other one's emergency
TEST_F(LinkedEmergencyStopTest, PowerCutOfBothMachines)
{
  constexpr auto kUnconfigured = lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED;
  constexpr auto kInactive = lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE;
  left.ctrl->disconnectStateClients();
  right->ctrl->disconnectStateClients();
  ASSERT_TRUE(left.waitFor(kUnconfigured));
  ASSERT_TRUE(right->waitFor(kUnconfigured));

  ASSERT_TRUE(waitUntil([&]() {return left.hw->configure().id() == kInactive;}));
  EXPECT_FALSE(left.activate());   // the other machine is still in its emergency
  ASSERT_TRUE(waitUntil([&]() {return right->hw->configure().id() == kInactive;}));
  EXPECT_TRUE(waitUntil([this]() {return left.activate();}, 1000ms, 50ms));
  EXPECT_TRUE(right->activate());
}

TEST_F(LinkedEmergencyStopTest, LosingTheOtherDriverIsAnEmergency)
{
  right.reset();
  EXPECT_TRUE(left.waitInactive(700ms));   // up to 400 ms without a message, plus scheduling
  EXPECT_FALSE(left.activate());
}
