#include "fr_client_library/robot_state.hpp"

#include <algorithm>
#include <cstring>

namespace fr_client_library
{
namespace
{
uint8_t u8(char c) { return static_cast<uint8_t>(c); }
}  // namespace

RobotState extractRobotState(const RawStateFrame & raw)
{
  RobotState s;
  s.frame_cnt = raw.frame_cnt;
  std::copy_n(raw.jt_cur_pos, 6, s.q_deg.begin());
  std::copy_n(raw.actual_qd, 6, s.qd_deg_s.begin());
  std::copy_n(raw.jt_cur_tor, 6, s.tau_raw.begin());
  std::copy_n(raw.jt_tgt_tor, 6, s.tau_target_raw.begin());
  std::copy_n(raw.flange_cur_pos, 6, s.flange_pose.begin());
  s.main_code = raw.main_code;
  s.sub_code = raw.sub_code;
  s.emergency_stop = raw.EmergencyStop;
  s.collision_state = raw.collisionState;
  s.safety_stop0 = raw.safety_stop0_state;
  s.safety_stop1 = raw.safety_stop1_state;
  s.robot_enable_state = raw.rbtEnableState;
  s.robot_state = raw.robot_state;
  s.mc_queue_len = raw.mc_queue_len;
  s.tool = raw.tool;
  s.gripper_active = raw.gripper_active;
  s.gripper_position = raw.gripper_position;
  s.gripper_motion_done = raw.gripper_motiondone;
  s.gripper_fault = raw.gripper_fault;
  return s;
}

void StateFrameParser::feed(const char * data, std::size_t size)
{
  buf_.append(data, size);
  std::size_t pos = 0;

  for (;;) {
    std::size_t h = pos;
    while (h + 1 < buf_.size() && !(u8(buf_[h]) == 0x5A && u8(buf_[h + 1]) == 0x5A)) {
      ++h;
    }
    if (h + 1 >= buf_.size()) {
      pos = (h < buf_.size() && u8(buf_[h]) == 0x5A) ? h : buf_.size();
      break;
    }
    pos = h;
    if (buf_.size() - pos < kStateFrameHeaderSize) {
      break;
    }

    const std::size_t data_len = static_cast<std::size_t>(u8(buf_[pos + 3])) |
      (static_cast<std::size_t>(u8(buf_[pos + 4])) << 8);
    const std::size_t total = data_len + kStateFrameOverhead;
    if (total < kMinStateFrameSize || total > kMaxStateFrameSize) {
      ++bad_frames_;
      ++pos;
      continue;
    }
    if (buf_.size() - pos < total) {
      break;
    }

    uint16_t sum = 0;
    for (std::size_t i = 0; i < total - 2; ++i) {
      sum = static_cast<uint16_t>(sum + u8(buf_[pos + i]));
    }
    const uint16_t wire_sum = static_cast<uint16_t>(
      u8(buf_[pos + total - 2]) | (static_cast<uint16_t>(u8(buf_[pos + total - 1])) << 8));
    if (sum != wire_sum) {
      ++bad_frames_;
      ++pos;
      continue;
    }

    RawStateFrame raw{};
    const std::size_t copy_bytes = std::min(total - 2, sizeof(RawStateFrame) - 2);
    std::memcpy(&raw, buf_.data() + pos, copy_bytes);
    raw.check_sum = wire_sum;
    frames_.push_back(extractRobotState(raw));
    pos += total;
  }

  buf_.erase(0, pos);
}

bool StateFrameParser::pop(RobotState & out)
{
  if (frames_.empty()) {
    return false;
  }
  out = frames_.front();
  frames_.pop_front();
  return true;
}

void StateFrameParser::clear()
{
  buf_.clear();
  frames_.clear();
}

}  // namespace fr_client_library
