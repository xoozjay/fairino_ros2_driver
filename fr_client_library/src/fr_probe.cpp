// Read-only probe: controller software version and live state stream (TCP 20003 & 20004).
// Usage: fr_probe <ip> [--watch]      (--watch: print once a second until Ctrl-C)
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <string>

#include "fr_client_library/robot_api.hpp"
#include "fr_client_library/robot_model.hpp"
#include "fr_client_library/state_stream.hpp"

using namespace fr_client_library;

namespace
{
volatile std::sig_atomic_t g_stop = 0;

void printState(const RobotState & st, uint64_t frame_num)
{
  std::printf(
    "frame_cnt=%u frames=%llu robot_state=%u main_code=%d sub_code=%d\n"
    "  estop=%u collision=%u si0=%u si1=%u enable=%d mc_queue_len=%d tool=%d\n"
    "  joints[deg]= %.3f %.3f %.3f %.3f %.3f %.3f\n"
    "  qd[deg/s]=   %.3f %.3f %.3f %.3f %.3f %.3f\n"
    "  flange=      %.3f %.3f %.3f mm  %.3f %.3f %.3f deg\n"
    "  gripper: active=0x%04x position=%u%% fault=%u motion_done=%u\n",
    st.frame_cnt, static_cast<unsigned long long>(frame_num), st.robot_state, st.main_code,
    st.sub_code, st.emergency_stop, st.collision_state, st.safety_stop0, st.safety_stop1,
    st.robot_enable_state, st.mc_queue_len, st.tool,
    st.q_deg[0], st.q_deg[1], st.q_deg[2], st.q_deg[3], st.q_deg[4], st.q_deg[5],
    st.qd_deg_s[0], st.qd_deg_s[1], st.qd_deg_s[2], st.qd_deg_s[3], st.qd_deg_s[4], st.qd_deg_s[5],
    st.flange_pose[0], st.flange_pose[1], st.flange_pose[2], st.flange_pose[3], st.flange_pose[4],
    st.flange_pose[5], st.gripper_active, st.gripper_position, st.gripper_fault,
    st.gripper_motion_done);
}
}  // namespace

int main(int argc, char ** argv)
{
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s <ip> [--watch]\n", argv[0]);
    return 2;
  }
  const std::string ip = argv[1];
  const bool watch = argc > 2 && std::strcmp(argv[2], "--watch") == 0;
  std::signal(SIGINT, [](int) { g_stop = 1; });

  RobotApi api(ip);
  if (!api.connect(std::chrono::milliseconds(1000))) {
    std::fprintf(stderr, "cannot connect to %s:20003\n", ip.c_str());
    return 1;
  }
  const auto info = api.getSoftwareVersion(std::chrono::milliseconds(1000));
  if (info.ok()) {
    const auto & v = info.value;
    const char * verdict = !v.parsed_version ? "UNPARSEABLE version" :
      isVerifiedVersion(*v.parsed_version) ? "verified" : "NOT verified";
    const char * description = descriptionModelFor(v.robot_model);
    std::printf(
      "model=%s (%s) software=%s (%s) controller=%s\n",
      v.robot_model.c_str(), description ? description : "no fr_description model",
      v.web_version.c_str(), verdict, v.controller_version.c_str());
  } else {
    std::fprintf(
      stderr, "GetSoftwareVersion failed: outcome=%d code=%d %s\n",
      static_cast<int>(info.status.outcome), info.status.code, info.status.message.c_str());
  }
  api.close();

  StateStream stream(ip);
  if (!stream.connect(std::chrono::milliseconds(1000))) {
    std::fprintf(stderr, "cannot connect to %s:20004\n", ip.c_str());
    return 1;
  }

  RobotState st;
  uint64_t frames = 0;
  auto next_print = std::chrono::steady_clock::now();
  do {
    const StreamStatus status = stream.readNext(st, std::chrono::milliseconds(2000));
    if (status == StreamStatus::Disconnected) {
      std::fprintf(stderr, "state connection lost\n");
      return 1;
    }
    if (status == StreamStatus::Timeout) {
      std::fprintf(stderr, "no state frame from %s:20004\n", ip.c_str());
      return 1;
    }
    ++frames;
    const auto now = std::chrono::steady_clock::now();
    if (!watch || now >= next_print) {
      printState(st, frames);
      next_print = now + std::chrono::seconds(1);
    }
  } while (watch && !g_stop);

  return 0;
}
