// Raw wire layout of Fairino 20004 state frame (baseline firmware 3.8.4).
//
// Layout copied from fairino-cpp-sdk v2.2.4-robot3.8.4 (robot_types.h,
// ROBOT_STATE_PKG), Apache-2.0, (c) FAIR-INNOVATION. Field order and types are
// unchanged. Software versions 3.7.6..3.9.8 only append fields before check_sum,
// keeping all offsets in the prefix identical. Packed, little-endian host assumed.
#pragma once

#include <cstddef>
#include <cstdint>

namespace fr_client_library
{
#pragma pack(push, 1)

struct RawRobotTime
{
  uint16_t year;
  uint8_t mouth;
  uint8_t day;
  uint8_t hour;
  uint8_t minute;
  uint8_t second;
  uint16_t millisecond;
};

struct RawRobotAuxState  // SDK: robot_aux_state
{
  uint8_t servoId;
  int32_t servoErrCode;
  int32_t servoState;
  double servoPos;
  float servoVel;
  float servoTorque;
};

struct RawExtAxisStatus  // SDK: EXT_AXIS_STATUS
{
  double pos;
  double vel;
  int32_t errorCode;
  uint8_t ready;
  uint8_t inPos;
  uint8_t alarm;
  uint8_t flerr;
  uint8_t nlimit;
  uint8_t pLimit;
  uint8_t mdbsOffLine;
  uint8_t mdbsTimeout;
  uint8_t homingStatus;
};

struct RawWeldingBreakoffState  // SDK: WELDING_BREAKOFF_STATE
{
  uint8_t breakOffState;
  uint8_t weldArcState;
};

struct RawStateFrame  // SDK: ROBOT_STATE_PKG (3.8.4)
{
  uint16_t frame_head;
  uint8_t frame_cnt;
  uint16_t data_len;
  uint8_t program_state;  // 1 stop, 2 run, 3 pause
  uint8_t robot_state;    // 1 stop, 2 run, 3 pause, 4 drag
  int32_t main_code;
  int32_t sub_code;
  uint8_t robot_mode;  // 0 auto, 1 manual
  double jt_cur_pos[6];
  double tl_cur_pos[6];
  double flange_cur_pos[6];
  double actual_qd[6];
  double actual_qdd[6];
  double target_TCP_CmpSpeed[2];
  double target_TCP_Speed[6];
  double actual_TCP_CmpSpeed[2];
  double actual_TCP_Speed[6];
  double jt_cur_tor[6];
  int32_t tool;
  int32_t user;
  uint8_t cl_dgt_output_h;
  uint8_t cl_dgt_output_l;
  uint8_t tl_dgt_output_l;
  uint8_t cl_dgt_input_h;
  uint8_t cl_dgt_input_l;
  uint8_t tl_dgt_input_l;
  uint16_t cl_analog_input[2];
  uint16_t tl_anglog_input;
  double ft_sensor_raw_data[6];
  double ft_sensor_data[6];
  uint8_t ft_sensor_active;
  uint8_t EmergencyStop;
  int32_t motion_done;
  uint8_t gripper_motiondone;
  int32_t mc_queue_len;
  uint8_t collisionState;  // 1 collision
  int32_t trajectory_pnum;
  uint8_t safety_stop0_state;  // SI0
  uint8_t safety_stop1_state;  // SI1
  uint8_t gripper_fault_id;
  uint16_t gripper_fault;
  uint16_t gripper_active;
  uint8_t gripper_position;
  int8_t gripper_speed;
  int8_t gripper_current;
  int32_t gripper_temp;
  int32_t gripper_voltage;
  RawRobotAuxState aux_state;
  RawExtAxisStatus extAxisStatus[4];
  uint16_t extDIState[8];
  uint16_t extDOState[8];
  uint16_t extAIState[4];
  uint16_t extAOState[4];
  int32_t rbtEnableState;
  double jointDriverTorque[6];
  double jointDriverTemperature[6];
  RawRobotTime robotTime;
  int32_t softwareUpgradeState;
  uint16_t endLuaErrCode;
  uint16_t cl_analog_output[2];
  uint16_t tl_analog_output;
  float gripperRotNum;
  uint8_t gripperRotSpeed;
  uint8_t gripperRotTorque;
  RawWeldingBreakoffState weldingBreakOffState;
  double jt_tgt_tor[6];
  int32_t smartToolState;
  float wideVoltageCtrlBoxTemp;
  uint16_t wideVoltageCtrlBoxFanCurrent;
  uint16_t check_sum;
};

#pragma pack(pop)

constexpr uint16_t kStateFrameMagic = 0x5A5A;
constexpr std::size_t kStateFrameHeaderSize = 5;   // frame_head(2) + frame_cnt(1) + data_len(2)
constexpr std::size_t kStateFrameOverhead = 7;     // total = data_len + 7
constexpr std::size_t kStateFrame384Size = 960;
constexpr std::size_t kMinStateFrameSize = 888;  // 3.7.6 frame size
constexpr std::size_t kMaxStateFrameSize = 4096;

static_assert(
  offsetof(RawStateFrame, rbtEnableState) + sizeof(int32_t) + 2 <= kMinStateFrameSize,
  "minimum frame must cover rbtEnableState and checksum");

static_assert(sizeof(RawStateFrame) == kStateFrame384Size, "3.8.4 state frame is 960 bytes");
static_assert(offsetof(RawStateFrame, frame_head) == 0, "");
static_assert(offsetof(RawStateFrame, frame_cnt) == 2, "");
static_assert(offsetof(RawStateFrame, data_len) == 3, "");
static_assert(offsetof(RawStateFrame, robot_state) == 6, "");
static_assert(offsetof(RawStateFrame, main_code) == 7, "");
static_assert(offsetof(RawStateFrame, sub_code) == 11, "");
static_assert(offsetof(RawStateFrame, jt_cur_pos) == 16, "");
static_assert(offsetof(RawStateFrame, flange_cur_pos) == 112, "");
static_assert(offsetof(RawStateFrame, actual_qd) == 160, "");
static_assert(offsetof(RawStateFrame, tool) == 432, "");
static_assert(offsetof(RawStateFrame, EmergencyStop) == 549, "");
static_assert(offsetof(RawStateFrame, gripper_motiondone) == 554, "");
static_assert(offsetof(RawStateFrame, mc_queue_len) == 555, "");
static_assert(offsetof(RawStateFrame, collisionState) == 559, "");
static_assert(offsetof(RawStateFrame, safety_stop0_state) == 564, "");
static_assert(offsetof(RawStateFrame, safety_stop1_state) == 565, "");
static_assert(offsetof(RawStateFrame, gripper_fault) == 567, "");
static_assert(offsetof(RawStateFrame, gripper_active) == 569, "");
static_assert(offsetof(RawStateFrame, gripper_position) == 571, "");
static_assert(offsetof(RawStateFrame, rbtEnableState) == 771, "");
static_assert(offsetof(RawStateFrame, check_sum) == kStateFrame384Size - 2, "");

}  // namespace fr_client_library
