#include <gtest/gtest.h>

#include <chrono>
#include <string>
#include <thread>
#include <vector>

#include "fake_controller.hpp"
#include "fr_client_library/instant_channel.hpp"

using namespace fr_client_library;

TEST(InstantChannelTest, EncodesSdk384StopFrameByteForByte)
{
  EXPECT_EQ(encodeStopFrame(), "/f/bIII44III102III4IIISTOPIII/b/f");
}

TEST(InstantChannelTest, ParsesChunkedRepliesAndResynchronizes)
{
  const std::string wire =
    "garbage/f/bIIIbadIII102III1III1III/b/f"
    "/f/bIII7III103III5IIIPAUSEIII/b/f"
    "/f/bIII44III102III1III1III/b/f";

  InstantFrameParser parser;
  std::vector<InstantFrame> out;
  for (std::size_t i = 0; i < wire.size(); ++i) {
    parser.feed(&wire[i], 1, out);
  }
  ASSERT_EQ(out.size(), 2u);
  EXPECT_EQ(out[0].cnt, 7);
  EXPECT_EQ(out[0].cmd_id, 103);
  EXPECT_EQ(out[0].content, "PAUSE");
  EXPECT_EQ(out[1].cnt, 44);
  EXPECT_EQ(out[1].cmd_id, 102);
  EXPECT_EQ(out[1].content, "1");
}

TEST(InstantChannelTest, SendsStopHandlesTimeoutSingleClientAndAsyncClose)
{
  FakeController ctrl;
  InstantChannel ch("127.0.0.1", ctrl.instantPort());
  EXPECT_EQ(ch.sendStop(std::chrono::milliseconds(100)), InstantStatus::Disconnected);

  ASSERT_TRUE(ch.connect(std::chrono::milliseconds(500)));
  EXPECT_TRUE(ch.connected());
  EXPECT_EQ(ch.sendStop(std::chrono::milliseconds(500)), InstantStatus::Ok);
  EXPECT_EQ(ctrl.stopCount(), 1u);

  // Secondary client does not get replies while first is connected.
  InstantChannel second("127.0.0.1", ctrl.instantPort());
  ASSERT_TRUE(second.connect(std::chrono::milliseconds(500)));
  EXPECT_EQ(second.sendStop(std::chrono::milliseconds(80)), InstantStatus::Timeout);
  EXPECT_FALSE(second.connected());

  // Timeout on active client closes the connection.
  ctrl.setInstantReplyEnabled(false);
  EXPECT_EQ(ch.sendStop(std::chrono::milliseconds(80)), InstantStatus::Timeout);
  EXPECT_FALSE(ch.connected());

  // Async close unblocks sendStop while reply is delayed.
  ctrl.setInstantReplyEnabled(true);
  ctrl.setInstantReplyDelay(std::chrono::milliseconds(1500));
  ASSERT_TRUE(ch.connect(std::chrono::milliseconds(500)));
  std::thread closer([&]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
      ch.close();
    });
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_EQ(ch.sendStop(std::chrono::milliseconds(2000)), InstantStatus::Disconnected);
  EXPECT_LT(std::chrono::steady_clock::now() - t0, std::chrono::milliseconds(500));
  closer.join();
}
