// Trimmed robot state exposed to the driver, plus the stream parser that turns
// raw TCP 20004 bytes into RobotState values.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>

#include "fr_client_library/robot_state_raw.hpp"

namespace fr_client_library
{
struct RobotState
{
  uint8_t frame_cnt = 0;
  std::array<double, 6> q_deg{};          // joint positions [deg]
  std::array<double, 6> qd_deg_s{};       // joint velocities [deg/s]
  // Raw torques: the vendor documents N*m, but they are not joint-side torque (docs/sdk_quirks.md R9).
  std::array<double, 6> tau_raw{};        // measured (jt_cur_tor)
  std::array<double, 6> tau_target_raw{}; // commanded (jt_tgt_tor); software before 3.8.2 does not send it: 0
  std::array<double, 6> flange_pose{};    // x, y, z [mm], rx, ry, rz [deg] (R = Rz*Ry*Rx)
  int32_t main_code = 0;
  int32_t sub_code = 0;
  uint8_t emergency_stop = 0;
  uint8_t collision_state = 0;
  uint8_t safety_stop0 = 0;
  uint8_t safety_stop1 = 0;
  int32_t robot_enable_state = 0;         // 1 = enabled
  uint8_t robot_state = 0;                // 4 = drag teaching
  int32_t mc_queue_len = 0;
  int32_t tool = 0;
  uint16_t gripper_active = 0;            // bit N-1 set when gripper N is active
  uint8_t gripper_position = 0;           // percent [0..100]
  uint8_t gripper_motion_done = 0;        // latched bits: 1 reached, 2 stalled, 3 both
  uint16_t gripper_fault = 0;
};

// Maps a validated raw frame onto the trimmed RobotState.
RobotState extractRobotState(const RawStateFrame & raw);

// Reassembles state frames from an arbitrary byte stream, verifying the 0x5A5A
// header, length bounds, and 16-bit checksum. Accepts frames of kMinStateFrameSize
// (888 B, 3.7.6) to kMaxStateFrameSize bytes, keeping only the common prefix.
class StateFrameParser
{
public:
  void feed(const char * data, std::size_t size);
  bool pop(RobotState & out);
  void clear();
  uint64_t badFrames() const { return bad_frames_; }

private:
  std::string buf_;
  std::deque<RobotState> frames_;
  uint64_t bad_frames_ = 0;
};

}  // namespace fr_client_library
