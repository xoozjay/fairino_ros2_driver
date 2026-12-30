#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <cstring>
#include <string>
#include <thread>

#include "fake_controller.hpp"
#include "fr_client_library/state_stream.hpp"

using namespace fr_client_library;

namespace
{
template<typename T>
void writeLe(std::string & buf, std::size_t offset, T value)
{
  std::memcpy(buf.data() + offset, &value, sizeof(T));
}

void finalizeChecksum(std::string & frame)
{
  const std::size_t total = frame.size();
  const uint16_t data_len = static_cast<uint16_t>(total - kStateFrameOverhead);
  writeLe<uint16_t>(frame, 0, kStateFrameMagic);
  writeLe<uint16_t>(frame, 3, data_len);
  uint16_t sum = 0;
  for (std::size_t i = 0; i < total - 2; ++i) {
    sum = static_cast<uint16_t>(sum + static_cast<uint8_t>(frame[i]));
  }
  writeLe<uint16_t>(frame, total - 2, sum);
}
}  // namespace

TEST(StateParserTest, ParsesExactDocumentedByteOffsets)
{
  std::string frame(kStateFrame384Size, '\0');
  frame[2] = static_cast<char>(42);
  writeLe<uint8_t>(frame, 6, 4);
  writeLe<int32_t>(frame, 7, 12);
  writeLe<int32_t>(frame, 11, 345);
  for (int i = 0; i < 6; ++i) {
    writeLe<double>(frame, 16 + i * sizeof(double), 10.5 + i);
    writeLe<double>(frame, 112 + i * sizeof(double), 100.0 + i);
    writeLe<double>(frame, 160 + i * sizeof(double), -2.25 * (i + 1));
    writeLe<double>(frame, 384 + i * sizeof(double), 3.5 * (i + 1));
    writeLe<double>(frame, 900 + i * sizeof(double), -1.5 * (i + 1));
  }
  writeLe<int32_t>(frame, 432, 3);
  writeLe<uint8_t>(frame, 549, 1);
  writeLe<uint8_t>(frame, 554, 2);
  writeLe<int32_t>(frame, 555, 7);
  writeLe<uint8_t>(frame, 559, 1);
  writeLe<uint8_t>(frame, 564, 1);
  writeLe<uint8_t>(frame, 565, 1);
  writeLe<uint16_t>(frame, 567, 9);
  writeLe<uint16_t>(frame, 569, 0x0003);
  writeLe<uint8_t>(frame, 571, 77);
  writeLe<int32_t>(frame, 771, 1);
  finalizeChecksum(frame);

  StateFrameParser parser;
  parser.feed(frame.data(), frame.size());
  RobotState st;
  ASSERT_TRUE(parser.pop(st));
  EXPECT_EQ(parser.badFrames(), 0u);
  EXPECT_EQ(st.frame_cnt, 42);
  EXPECT_EQ(st.robot_state, 4);
  EXPECT_EQ(st.main_code, 12);
  EXPECT_EQ(st.sub_code, 345);
  for (int i = 0; i < 6; ++i) {
    EXPECT_DOUBLE_EQ(st.q_deg[i], 10.5 + i);
    EXPECT_DOUBLE_EQ(st.flange_pose[i], 100.0 + i);
    EXPECT_DOUBLE_EQ(st.qd_deg_s[i], -2.25 * (i + 1));
    EXPECT_DOUBLE_EQ(st.tau_raw[i], 3.5 * (i + 1));
    EXPECT_DOUBLE_EQ(st.tau_target_raw[i], -1.5 * (i + 1));
  }
  EXPECT_EQ(st.tool, 3);
  EXPECT_EQ(st.emergency_stop, 1);
  EXPECT_EQ(st.gripper_motion_done, 2);
  EXPECT_EQ(st.mc_queue_len, 7);
  EXPECT_EQ(st.collision_state, 1);
  EXPECT_EQ(st.safety_stop0, 1);
  EXPECT_EQ(st.safety_stop1, 1);
  EXPECT_EQ(st.gripper_fault, 9);
  EXPECT_EQ(st.gripper_active, 0x0003);
  EXPECT_EQ(st.gripper_position, 77);
  EXPECT_EQ(st.robot_enable_state, 1);
  EXPECT_FALSE(parser.pop(st));
}

TEST(StateParserTest, AcceptsFramesFrom888To2075BytesAndRejectsTooShort)
{
  for (const std::size_t sz : {std::size_t{888}, std::size_t{960}, std::size_t{2075}}) {
    std::string frame(sz, '\0');
    if (sz > kStateFrame384Size) {
      // Fill trailing bytes beyond 3.8.4 layout with non-zero data; parser must ignore them.
      std::memset(frame.data() + kStateFrame384Size - 2, 0x5E, sz - kStateFrame384Size);
    }
    frame[2] = static_cast<char>(17);
    writeLe<int32_t>(frame, 771, 1);
    writeLe<double>(frame, 16, -45.25);
    finalizeChecksum(frame);

    StateFrameParser parser;
    parser.feed(frame.data(), frame.size());
    RobotState st;
    ASSERT_TRUE(parser.pop(st)) << "size=" << sz;
    EXPECT_EQ(st.frame_cnt, 17);
    EXPECT_EQ(st.robot_enable_state, 1);
    EXPECT_DOUBLE_EQ(st.q_deg[0], -45.25);
  }

  std::string too_short(887, '\0');
  finalizeChecksum(too_short);
  StateFrameParser parser;
  parser.feed(too_short.data(), too_short.size());
  RobotState st;
  EXPECT_FALSE(parser.pop(st));
  EXPECT_GE(parser.badFrames(), 1u);
}

TEST(StateParserTest, ResynchronizesAcrossGarbageAndChunkedInput)
{
  std::string bad(kStateFrame384Size, '\0');
  finalizeChecksum(bad);
  bad[20] ^= 0x01;  // corrupt checksum

  std::string good1(kStateFrame384Size, '\0');
  good1[2] = 1;
  writeLe<int32_t>(good1, 771, 1);
  finalizeChecksum(good1);

  std::string good2(kStateFrame384Size, '\0');
  good2[2] = 2;
  writeLe<int32_t>(good2, 771, 1);
  finalizeChecksum(good2);

  const std::string wire = std::string("\x5A\x00garbage", 9) + bad + good1 + good2;
  StateFrameParser parser;
  for (std::size_t i = 0; i < wire.size(); ++i) {
    parser.feed(&wire[i], 1);
  }

  RobotState s1, s2;
  ASSERT_TRUE(parser.pop(s1));
  ASSERT_TRUE(parser.pop(s2));
  EXPECT_FALSE(parser.pop(s2));
  EXPECT_EQ(s1.frame_cnt, 1);
  EXPECT_EQ(s2.frame_cnt, 2);
  EXPECT_GE(parser.badFrames(), 1u);
}

TEST(StateStreamTest, ReadsFramesDetectsTimeoutAndDisconnect)
{
  FakeController::Options opt;
  opt.state_period = std::chrono::milliseconds(0);  // manual push
  FakeController ctrl(opt);

  ctrl.modifyState([](RawStateFrame & s) {
      s.jt_cur_pos[0] = 12.5;
      s.rbtEnableState = 1;
    });

  StateStream stream("127.0.0.1", ctrl.statePort());
  ASSERT_TRUE(stream.connect(std::chrono::milliseconds(500)));

  RobotState st;
  EXPECT_EQ(stream.readNext(st, std::chrono::milliseconds(40)), StreamStatus::Timeout);

  ctrl.pushStateFrame();
  ASSERT_EQ(stream.readNext(st, std::chrono::milliseconds(200)), StreamStatus::Ok);
  EXPECT_DOUBLE_EQ(st.q_deg[0], 12.5);
  EXPECT_EQ(st.robot_enable_state, 1);

  ctrl.disconnectStateClients();
  EXPECT_EQ(stream.readNext(st, std::chrono::milliseconds(200)), StreamStatus::Disconnected);
  EXPECT_FALSE(stream.connected());
}

TEST(StateStreamTest, EnforcesSingleClientAndUnblocksOnClose)
{
  FakeController::Options opt;
  opt.state_period = std::chrono::milliseconds(10);
  FakeController ctrl(opt);

  StateStream first("127.0.0.1", ctrl.statePort());
  StateStream second("127.0.0.1", ctrl.statePort());
  ASSERT_TRUE(first.connect(std::chrono::milliseconds(500)));

  RobotState st;
  ASSERT_EQ(first.readNext(st, std::chrono::milliseconds(200)), StreamStatus::Ok);

  ASSERT_TRUE(second.connect(std::chrono::milliseconds(500)));
  // Secondary client stays silent while first holds 20004.
  EXPECT_EQ(second.readNext(st, std::chrono::milliseconds(60)), StreamStatus::Timeout);

  // Closing `first` frees 20004 for `second`.
  first.close();
  ASSERT_EQ(second.readNext(st, std::chrono::milliseconds(300)), StreamStatus::Ok);

  // Closing `second` from another thread wakes a blocked readNext().
  FakeController::Options manual_opt;
  manual_opt.state_period = std::chrono::milliseconds(0);
  FakeController quiet_ctrl(manual_opt);
  StateStream blocked("127.0.0.1", quiet_ctrl.statePort());
  ASSERT_TRUE(blocked.connect(std::chrono::milliseconds(500)));

  std::thread closer([&]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      blocked.close();
    });
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_EQ(blocked.readNext(st, std::chrono::milliseconds(2000)), StreamStatus::Disconnected);
  const auto elapsed = std::chrono::steady_clock::now() - t0;
  EXPECT_LT(elapsed, std::chrono::milliseconds(500));
  closer.join();
}
