// Protocol-level fake Fairino controller (ports 20004, 20003, 8080) for tests.
//
// Listens on 127.0.0.1 with ephemeral ports by default and mimics firmware 3.8.4
// wire behavior: single-client 20004 and 8080 streams, Abyss HTTP/1.1 keep-alive
// (max 30 requests per connection), and xmlrpc-c RPC encoding/decoding.
#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "fr_client_library/raw_state_frame.hpp"

namespace fr_client_library
{
class FakeController
{
public:
  struct Options
  {
    uint16_t state_port = 0;    // 0 = ephemeral
    uint16_t rpc_port = 0;      // 0 = ephemeral
    uint16_t instant_port = 0;  // 0 = ephemeral
    std::chrono::milliseconds state_period{8};  // 0 = manual push only
    std::size_t state_frame_size = kStateFrame384Size;
  };

  struct ServoJCall
  {
    std::array<double, 6> q_deg{};
    double cmd_t_s = 0.0;
  };

  struct ActGripperCall
  {
    int index = 0;
    int action = 0;
  };

  struct MoveGripperCall
  {
    int index = 0;
    int pos_pct = 0;
    int vel_pct = 0;
    int force_pct = 0;
    int max_time_ms = 0;
    int block = 0;
  };

  FakeController();
  explicit FakeController(Options options);
  ~FakeController();

  FakeController(const FakeController &) = delete;
  FakeController & operator=(const FakeController &) = delete;

  uint16_t statePort() const;
  uint16_t rpcPort() const;
  uint16_t instantPort() const;

  // ---- 20004 state stream controls ----
  void setState(const RawStateFrame & state);
  void modifyState(const std::function<void(RawStateFrame &)> & fn);
  void setStateFrameSize(std::size_t size);
  void pushStateFrame();
  void pushRawStateBytes(const std::string & bytes);
  void disconnectStateClients();
  std::size_t stateClientCount() const;

  // ---- 20003 XML-RPC configuration & inspection ----
  void setVersionInfo(
    std::string robot_model, std::string web_version, std::string controller_version);
  void setPayloadInfo(
    double weight_kg, std::array<double, 3> cog_mm, std::array<double, 6> tcp_offset);
  void setMethodError(const std::string & method, int errcode);
  void clearMethodError(const std::string & method);
  void setMethodDelay(const std::string & method, std::chrono::milliseconds delay);
  void forceNextConnectionClose();
  void dropNextRpcAfterRecv();

  std::size_t rpcConnectionCount() const;
  std::size_t callCount(const std::string & method) const;
  std::vector<ServoJCall> servoJCalls() const;
  std::vector<ActGripperCall> actGripperCalls() const;
  std::vector<MoveGripperCall> moveGripperCalls() const;

  // ---- 8080 instant command controls ----
  void setInstantReplyEnabled(bool enabled);
  void setInstantReplyDelay(std::chrono::milliseconds delay);
  std::size_t stopCount() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace fr_client_library
