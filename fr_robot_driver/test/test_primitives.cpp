#include <gtest/gtest.h>

#include <cstdio>
#include <string>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "fr_robot_driver/fk_checker.hpp"
#include "fr_robot_driver/spsc_ring.hpp"
#include "fr_robot_driver/state_snapshot.hpp"
#include "fr_robot_driver/status_reporter.hpp"
#include "fr_robot_driver/triple_buffer.hpp"
#include "test_urdf_helper.hpp"

using namespace fr_robot_driver;

namespace
{
std::string runCommand(const std::string & cmd)
{
  std::string out;
  FILE * pipe = popen(cmd.c_str(), "r");
  if (!pipe) {
    return out;
  }
  char buf[4096];
  while (const std::size_t n = std::fread(buf, 1, sizeof(buf), pipe)) {
    out.append(buf, n);
  }
  pclose(pipe);
  return out;
}

std::string findValue(const diagnostic_msgs::msg::DiagnosticStatus & msg, const std::string & key)
{
  for (const auto & kv : msg.values) {
    if (kv.key == key) {
      return kv.value;
    }
  }
  return "";
}
}  // namespace

TEST(TripleBufferTest, LatestPublishedWins)
{
  TripleBuffer<int> tb(0);
  EXPECT_EQ(tb.read(), 0);
  tb.publish(1);
  tb.publish(2);
  tb.publish(3);
  EXPECT_EQ(tb.read(), 3);
  EXPECT_EQ(tb.read(), 3);
  tb.publish(4);
  EXPECT_EQ(tb.read(), 4);
}

TEST(SpscRingTest, FullCapacityAndClear)
{
  SpscRing<int, 256> ring;
  EXPECT_TRUE(ring.empty());
  for (int i = 0; i < 256; ++i) {
    EXPECT_TRUE(ring.push(i));
  }
  EXPECT_FALSE(ring.push(999));
  EXPECT_EQ(ring.size(), 256u);

  int out = -1;
  EXPECT_TRUE(ring.pop(out));
  EXPECT_EQ(out, 0);
  EXPECT_TRUE(ring.push(256));

  ring.clear();
  EXPECT_TRUE(ring.empty());
  EXPECT_FALSE(ring.pop(out));
}

TEST(FaultClassifyTest, PriorityOrder)
{
  StateSnapshot snap;
  snap.link_up = false;
  snap.raw.emergency_stop = 1;
  snap.raw.main_code = 1;
  snap.raw.robot_enable_state = 1;
  EXPECT_EQ(classifyFault(snap, 0, true), 3);

  snap.link_up = true;
  EXPECT_EQ(classifyFault(snap, 0, true), 2);
  EXPECT_EQ(classifyFault(snap, 1, false), 3);

  snap.raw.emergency_stop = 0;
  EXPECT_EQ(classifyFault(snap, 0, false), 1);

  snap.raw.main_code = 0;
  EXPECT_EQ(classifyFault(snap, 0, false), 0);
  EXPECT_EQ(classifyFault(snap, 0, true), 1);

  snap.raw.robot_state = 4;  // drag teaching
  EXPECT_EQ(classifyFault(snap, 0, false), 1);
}

TEST(GripperOpeningTrackerTest, HoldsAcrossStaleNonZeroBeforeZeroFrame)
{
  GripperOpeningTracker tracker;
  fr_client_library::RobotState raw{};
  raw.gripper_active = 0;

  auto r = tracker.update(raw, true, 1, 0, -1);
  EXPECT_DOUBLE_EQ(r.opening_m, 0.04);
  EXPECT_EQ(r.source, GripperPositionSource::UnknownNotActive);

  // Just activated: frame reports 0% and motion_done == 0 -> inferred open
  raw.gripper_active = 1;
  raw.gripper_position = 0;
  raw.gripper_motion_done = 0;
  r = tracker.update(raw, true, 1, 0, -1);
  EXPECT_DOUBLE_EQ(r.opening_m, 0.04);
  EXPECT_EQ(r.source, GripperPositionSource::InferredOpenAfterActivation);

  // Frame reports 50% -> 0.02 m
  raw.gripper_position = 50;
  raw.gripper_motion_done = 1;
  r = tracker.update(raw, true, 1, 0, -1);
  EXPECT_DOUBLE_EQ(r.opening_m, 0.02);
  EXPECT_EQ(r.source, GripperPositionSource::Frame);

  // New move to 80%: stale 50% arrives during RPC before 0% blind window;
  // subsequent (pos=0, done=1) must STILL hold 0.02 m until non-zero arrives after 0%.
  r = tracker.update(raw, true, 1, 1, 80);
  EXPECT_DOUBLE_EQ(r.opening_m, 0.02);
  EXPECT_EQ(r.source, GripperPositionSource::Frame);

  raw.gripper_position = 0;
  raw.gripper_motion_done = 1;
  r = tracker.update(raw, true, 1, 1, 80);
  EXPECT_DOUBLE_EQ(r.opening_m, 0.02);
  EXPECT_EQ(r.source, GripperPositionSource::HeldDuringMotion);

  raw.gripper_position = 75;
  raw.gripper_motion_done = 0;
  r = tracker.update(raw, true, 1, 1, 80);
  EXPECT_DOUBLE_EQ(r.opening_m, 0.03);
  EXPECT_EQ(r.source, GripperPositionSource::Frame);

  // Move to 0% reaches 0% with motion_done==1 -> 0.0 m from Frame
  raw.gripper_position = 0;
  raw.gripper_motion_done = 1;
  r = tracker.update(raw, true, 1, 2, 0);
  EXPECT_DOUBLE_EQ(r.opening_m, 0.0);
  EXPECT_EQ(r.source, GripperPositionSource::Frame);
}

TEST(FkCheckerTest, RealFrDescriptionXacroChainMatchesKnownPoses)
{
  const std::string desc_share =
    ament_index_cpp::get_package_share_directory("fr_description");
  const std::string cmd =
    "xacro " + desc_share + "/urdf/fr.urdf.xacro model:=fairino5_v6 tf_prefix:=left_";
  const std::string urdf_xml = runCommand(cmd);
  ASSERT_FALSE(urdf_xml.empty()) << "failed to run: " << cmd;

  FkChecker checker;
  std::string err;
  ASSERT_TRUE(checker.initFromUrdf(urdf_xml, "left_", err)) << err;

  // Zero configuration
  const std::array<double, 6> q0{};
  const std::array<double, 6> flange0{-820.01, -202.1, 50.0, 90.0, 0.0, 0.0};
  const auto res0 = checker.check(q0, flange0, 0.5, 0.1);
  EXPECT_TRUE(res0.ok) << res0.detail;

  // Base rotated +90 deg around Z
  const std::array<double, 6> q90{90.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  const std::array<double, 6> flange90{202.1, -820.01, 50.0, 90.0, 0.0, 90.0};
  const auto res90 = checker.check(q90, flange90, 0.5, 0.1);
  EXPECT_TRUE(res90.ok) << res90.detail;

  // Wrong flange position fails tolerance
  const std::array<double, 6> bad_flange{-800.0, -202.1, 50.0, 90.0, 0.0, 0.0};
  const auto bad = checker.check(q0, bad_flange, 10.0, 1.0);
  EXPECT_FALSE(bad.ok);
  EXPECT_NEAR(bad.pos_error_mm, 20.01, 0.1);
}

TEST(StatusReporterTest, UnknownValuesCadenceAndReconnectWhileUnconfigured)
{
  StatusReporter reporter("fr_robot", "127.0.0.1", true, 1);
  const auto t0 = std::chrono::steady_clock::now();
  const auto u0 = std::chrono::system_clock::now();

  // 1. Never received frame -> WARN, frame values "unknown", last_frame_age_ms "none"
  StatusReporter::Input in;
  in.hw_state = HardwareState::Unconfigured;
  in.snap.link_up = false;
  in.snap.ever_received = false;
  in.now_steady = t0;
  in.now_utc = u0;

  diagnostic_msgs::msg::DiagnosticStatus msg;
  ASSERT_TRUE(reporter.evaluate(in, msg));
  EXPECT_EQ(msg.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
  EXPECT_EQ(findValue(msg, "main_code"), "unknown");
  EXPECT_EQ(findValue(msg, "sub_code"), "unknown");
  EXPECT_EQ(findValue(msg, "enabled"), "unknown");
  EXPECT_EQ(findValue(msg, "gripper_active"), "unknown");
  EXPECT_EQ(findValue(msg, "servo_queue_len"), "unknown");
  EXPECT_EQ(findValue(msg, "gripper_position"), "unknown");
  EXPECT_EQ(findValue(msg, "last_frame_age_ms"), "none");
  EXPECT_EQ(findValue(msg, "previous"), "none");

  // 2. Link up + Inactive -> immediate publish (OK)
  in.hw_state = HardwareState::Inactive;
  in.snap.link_up = true;
  in.snap.ever_received = true;
  in.snap.raw.robot_enable_state = 1;
  in.snap.frame_time = t0 + std::chrono::milliseconds(50);
  in.now_steady = t0 + std::chrono::milliseconds(50);
  ASSERT_TRUE(reporter.evaluate(in, msg));
  EXPECT_EQ(msg.level, diagnostic_msgs::msg::DiagnosticStatus::OK);

  // 3. Only servo_queue_len changes within < 1 s -> NOT published
  in.snap.raw.mc_queue_len = 3;
  in.now_steady = t0 + std::chrono::milliseconds(200);
  EXPECT_FALSE(reporter.evaluate(in, msg));

  // 4. At >= 1 s since last publish -> 1 Hz heartbeat publishes
  in.now_steady = t0 + std::chrono::milliseconds(1050);
  EXPECT_TRUE(reporter.evaluate(in, msg));

  // 5. Pre-queue key change (enabled) within < 1 s -> publishes immediately
  in.snap.raw.robot_enable_state = 0;
  in.now_steady = t0 + std::chrono::milliseconds(1150);
  ASSERT_TRUE(reporter.evaluate(in, msg));
  EXPECT_EQ(msg.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);

  // 6. Link loss followed by reconnect while Unconfigured (stale expected_link_loss_count)
  in.hw_state = HardwareState::Unconfigured;
  in.snap.link_up = false;
  in.snap.link_loss_count = 1;
  in.expected_link_loss_count = 0;
  in.now_steady = t0 + std::chrono::milliseconds(1200);
  in.now_utc = u0 + std::chrono::seconds(1);
  ASSERT_TRUE(reporter.evaluate(in, msg));
  EXPECT_EQ(msg.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);

  in.snap.link_up = true;
  in.snap.raw.robot_enable_state = 1;
  in.snap.frame_time = t0 + std::chrono::milliseconds(1300);
  in.now_steady = t0 + std::chrono::milliseconds(1300);
  in.now_utc = u0 + std::chrono::seconds(2);
  ASSERT_TRUE(reporter.evaluate(in, msg));
  EXPECT_EQ(msg.level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
  EXPECT_EQ(findValue(msg, "fault_class"), "0");
  EXPECT_EQ(findValue(msg, "link"), "up");
  EXPECT_NE(findValue(msg, "previous").find("link down"), std::string::npos);
}

TEST(StatusReporterTest, LinkedEmergencyStopHidesNoOwnFault)
{
  StatusReporter::Input in;
  in.hw_state = HardwareState::Inactive;
  in.snap.link_up = true;
  in.snap.ever_received = true;
  in.snap.raw.robot_enable_state = 1;
  in.linked_estop = "/bob/bob_fr_robot_hw/emergency_stop";
  in.now_steady = std::chrono::steady_clock::now();
  in.now_utc = std::chrono::system_clock::now();

  StatusReporter reporter("fr_robot", "127.0.0.1", true, 1);
  diagnostic_msgs::msg::DiagnosticStatus msg;
  ASSERT_TRUE(reporter.evaluate(in, msg));
  EXPECT_EQ(msg.level, diagnostic_msgs::msg::DiagnosticStatus::ERROR);
  EXPECT_EQ(findValue(msg, "fault_class"), "0");
  EXPECT_EQ(findValue(msg, "linked_estop"), in.linked_estop);
  EXPECT_NE(msg.message.find(in.linked_estop), std::string::npos);

  in.snap.raw.collision_state = 1;
  ASSERT_TRUE(reporter.evaluate(in, msg));
  EXPECT_EQ(findValue(msg, "fault_class"), "1");
  EXPECT_NE(msg.message.find("collision"), std::string::npos);
  EXPECT_NE(msg.message.find(in.linked_estop), std::string::npos);

  in.snap.link_up = false;
  ASSERT_TRUE(reporter.evaluate(in, msg));
  EXPECT_EQ(findValue(msg, "fault_class"), "3");
  EXPECT_NE(msg.message.find("link down"), std::string::npos);

  in.snap.link_up = true;
  in.snap.raw.collision_state = 0;
  in.linked_estop.clear();
  ASSERT_TRUE(reporter.evaluate(in, msg));
  EXPECT_EQ(msg.level, diagnostic_msgs::msg::DiagnosticStatus::OK);
  EXPECT_EQ(findValue(msg, "linked_estop"), "none");
}

TEST(StatusReporterTest, NamesTheCauseOfAProtectiveStop)
{
  StatusReporter::Input in;
  in.hw_state = HardwareState::Inactive;
  in.snap.link_up = true;
  in.snap.ever_received = true;
  in.snap.raw.robot_enable_state = 1;
  in.now_steady = std::chrono::steady_clock::now();
  in.now_utc = std::chrono::system_clock::now();

  StatusReporter reporter("fr_robot", "127.0.0.1", true, 1);
  diagnostic_msgs::msg::DiagnosticStatus msg;
  in.protective_stop = ProtectiveStop::PointQueueFull;
  ASSERT_TRUE(reporter.evaluate(in, msg));
  EXPECT_EQ(findValue(msg, "fault_class"), "1");
  EXPECT_NE(msg.message.find("point queue full"), std::string::npos);
  EXPECT_EQ(msg.message.find("gripper"), std::string::npos);

  in.protective_stop = ProtectiveStop::ArmMovedDuringGripper;
  ASSERT_TRUE(reporter.evaluate(in, msg));
  EXPECT_NE(msg.message.find("gripper busy"), std::string::npos);
}
