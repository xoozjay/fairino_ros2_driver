#include <gtest/gtest.h>

#include <chrono>
#include <thread>

#include "fake_controller.hpp"
#include "fr_client_library/robot_api.hpp"

using namespace fr_client_library;

TEST(RobotApiTest, CallsAllMethodsWithExpectedWireArguments)
{
  FakeController::Options opts;
  opts.state_period = std::chrono::milliseconds(10);
  FakeController ctrl(opts);
  ctrl.setVersionInfo("FR5-V1-002(V6.0)", "v3.8.4.2", "V3.8.15-QX");
  ctrl.setPayloadInfo(2.25, {1.0, -2.0, 35.0}, {0.0, 0.0, 140.0, 0.0, 90.0, 0.0});

  RobotApi api("127.0.0.1", ctrl.rpcPort());
  ASSERT_TRUE(api.connect(std::chrono::milliseconds(500)));
  EXPECT_TRUE(api.connected());

  const auto ver = api.getSoftwareVersion(std::chrono::milliseconds(500));
  ASSERT_TRUE(ver.ok());
  EXPECT_EQ(ver.value.robot_model, "FR5-V1-002(V6.0)");
  EXPECT_EQ(ver.value.web_version, "v3.8.4.2");
  EXPECT_EQ(ver.value.controller_version, "V3.8.15-QX");
  ASSERT_TRUE(ver.value.parsed_version.has_value());
  EXPECT_EQ(*ver.value.parsed_version, (SoftwareVersion{3, 8, 4}));

  const auto period = api.getRealtimeStateSamplePeriod(std::chrono::milliseconds(500));
  ASSERT_TRUE(period.ok());
  EXPECT_EQ(period.value, 10);

  const auto payload = api.getTargetPayload(std::chrono::milliseconds(500));
  ASSERT_TRUE(payload.ok());
  EXPECT_DOUBLE_EQ(payload.value, 2.25);

  const auto cog = api.getTargetPayloadCog(std::chrono::milliseconds(500));
  ASSERT_TRUE(cog.ok());
  EXPECT_DOUBLE_EQ(cog.value[0], 1.0);
  EXPECT_DOUBLE_EQ(cog.value[1], -2.0);
  EXPECT_DOUBLE_EQ(cog.value[2], 35.0);

  const auto tcp = api.getTcpOffset(std::chrono::milliseconds(500));
  ASSERT_TRUE(tcp.ok());
  EXPECT_DOUBLE_EQ(tcp.value[2], 140.0);
  EXPECT_DOUBLE_EQ(tcp.value[4], 90.0);

  EXPECT_TRUE(api.servoMoveStart(std::chrono::milliseconds(500)).ok());
  const JointArray q{1.0, -2.0, 3.0, -4.0, 5.0, -6.0};
  EXPECT_TRUE(api.servoJ(q, 8, std::chrono::milliseconds(500)).ok());
  EXPECT_TRUE(api.servoMoveEnd(std::chrono::milliseconds(500)).ok());
  EXPECT_TRUE(api.resetAllError(std::chrono::milliseconds(500)).ok());
  EXPECT_TRUE(api.actGripper(1, std::chrono::milliseconds(500)).ok());
  EXPECT_TRUE(api.moveGripper(1, 60, 50, 30, 30000, std::chrono::milliseconds(500)).ok());

  EXPECT_EQ(ctrl.rpcConnectionCount(), 1u);

  const auto sj = ctrl.servoJCalls();
  ASSERT_EQ(sj.size(), 1u);
  EXPECT_EQ(sj[0].q_deg, q);
  EXPECT_DOUBLE_EQ(sj[0].cmd_t_s, 0.008);

  const auto ag = ctrl.actGripperCalls();
  ASSERT_EQ(ag.size(), 1u);
  EXPECT_EQ(ag[0].index, 1);
  EXPECT_EQ(ag[0].action, 1);

  const auto mg = ctrl.moveGripperCalls();
  ASSERT_EQ(mg.size(), 1u);
  EXPECT_EQ(mg[0].index, 1);
  EXPECT_EQ(mg[0].pos_pct, 60);
  EXPECT_EQ(mg[0].vel_pct, 50);
  EXPECT_EQ(mg[0].force_pct, 30);
  EXPECT_EQ(mg[0].max_time_ms, 30000);
  EXPECT_EQ(mg[0].block, 1);
}

TEST(RobotApiTest, ReportsControllerErrorWithoutDroppingConnection)
{
  FakeController ctrl;
  ctrl.setMethodError("ServoJ", 14);

  RobotApi api("127.0.0.1", ctrl.rpcPort());
  ASSERT_TRUE(api.connect(std::chrono::milliseconds(500)));

  const ApiStatus err = api.servoJ({0, 0, 0, 0, 0, 0}, 8, std::chrono::milliseconds(500));
  EXPECT_EQ(err.outcome, ApiOutcome::ControllerError);
  EXPECT_EQ(err.code, 14);

  ctrl.clearMethodError("ServoJ");
  EXPECT_TRUE(api.servoJ({0, 0, 0, 0, 0, 0}, 8, std::chrono::milliseconds(500)).ok());
  EXPECT_EQ(ctrl.rpcConnectionCount(), 1u);
}

TEST(RobotApiTest, RotatesBefore30RequestsOnConnectionCloseAndAfterIdleTimeout)
{
  FakeController ctrl;
  RobotApi api("127.0.0.1", ctrl.rpcPort());
  ASSERT_TRUE(api.connect(std::chrono::milliseconds(500)));

  for (int i = 0; i < 65; ++i) {
    ASSERT_TRUE(api.servoJ({static_cast<double>(i), 0, 0, 0, 0, 0}, 8,
      std::chrono::milliseconds(500)).ok()) << "i=" << i;
  }
  EXPECT_EQ(ctrl.servoJCalls().size(), 65u);
  EXPECT_EQ(ctrl.rpcConnectionCount(), 3u);  // 29 + 29 + 7

  ctrl.forceNextConnectionClose();
  ASSERT_TRUE(api.servoMoveStart(std::chrono::milliseconds(500)).ok());
  ASSERT_TRUE(api.servoMoveEnd(std::chrono::milliseconds(500)).ok());
  EXPECT_EQ(ctrl.rpcConnectionCount(), 4u);

  // Idle timeout rotation between calls.
  RobotApi::Options fast_idle;
  fast_idle.max_requests_per_connection = 29;
  fast_idle.max_idle = std::chrono::milliseconds(50);
  RobotApi idle_api("127.0.0.1", ctrl.rpcPort(), fast_idle);
  ASSERT_TRUE(idle_api.connect(std::chrono::milliseconds(500)));
  ASSERT_TRUE(idle_api.servoMoveStart(std::chrono::milliseconds(500)).ok());
  const std::size_t base_conns = ctrl.rpcConnectionCount();
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  ASSERT_TRUE(idle_api.servoMoveEnd(std::chrono::milliseconds(500)).ok());
  EXPECT_EQ(ctrl.rpcConnectionCount(), base_conns + 1);
}

TEST(RobotApiTest, NeverImplicitlyResendsWhenConnectionDropsMidCall)
{
  FakeController ctrl;
  RobotApi api("127.0.0.1", ctrl.rpcPort());
  ASSERT_TRUE(api.connect(std::chrono::milliseconds(500)));

  // Establish keep-alive first, then drop the socket mid-response on the next call.
  ASSERT_TRUE(api.servoMoveStart(std::chrono::milliseconds(500)).ok());
  ctrl.dropNextRpcAfterRecv();

  const ApiStatus st = api.servoJ({1, 2, 3, 4, 5, 6}, 8, std::chrono::milliseconds(500));
  EXPECT_EQ(st.outcome, ApiOutcome::NoResponse);
  EXPECT_EQ(ctrl.callCount("ServoJ"), 1u);
}

TEST(RobotApiTest, HandlesNotConnectedTimeoutAndAsyncClose)
{
  FakeController ctrl;
  RobotApi api("127.0.0.1", ctrl.rpcPort());
  EXPECT_FALSE(api.connected());
  EXPECT_EQ(api.resetAllError(std::chrono::milliseconds(100)).outcome, ApiOutcome::NoResponse);

  ASSERT_TRUE(api.connect(std::chrono::milliseconds(500)));

  // Per-call timeout returns NoResponse.
  ctrl.setMethodDelay("ResetAllError", std::chrono::milliseconds(200));
  EXPECT_EQ(api.resetAllError(std::chrono::milliseconds(40)).outcome, ApiOutcome::NoResponse);

  // Async close unblocks an in-flight call promptly.
  ctrl.setMethodDelay("ResetAllError", std::chrono::milliseconds(1500));
  std::thread closer([&]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(40));
      api.close();
    });
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_EQ(api.resetAllError(std::chrono::milliseconds(2000)).outcome, ApiOutcome::NoResponse);
  EXPECT_LT(std::chrono::steady_clock::now() - t0, std::chrono::milliseconds(500));
  closer.join();
  EXPECT_FALSE(api.connected());
}
