// Synchronous TCP 20004 state stream reader (no internal thread).
#pragma once

#include <chrono>
#include <cstdint>
#include <string>

#include "fr_client_library/robot_state.hpp"
#include "fr_client_library/tcp_socket.hpp"

namespace fr_client_library
{
enum class StreamStatus
{
  Ok,
  Timeout,
  Disconnected,
};

class StateStream
{
public:
  explicit StateStream(std::string ip, uint16_t port = 20004);

  bool connect(std::chrono::milliseconds timeout);
  void close();
  bool connected() const { return sock_.isOpen(); }

  // Blocks up to `timeout` waiting for the next valid state frame.
  StreamStatus readNext(RobotState & out, std::chrono::milliseconds timeout);

  uint64_t badFrames() const { return parser_.badFrames(); }

private:
  std::string ip_;
  uint16_t port_;
  TcpSocket sock_;
  StateFrameParser parser_;
};

}  // namespace fr_client_library
