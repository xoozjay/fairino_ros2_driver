// Instant-command channel (TCP 8080) of firmware 3.8.4.
//
// Frames follow fairino-cpp-sdk v2.2.4-robot3.8.4 byte for byte (including the
// fixed counter 44 of STOP). Sends synchronously and waits for the reply matching
// the command id; timeouts or I/O failures close the connection so no command
// lingers in a stale stream.
#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "fr_client_library/tcp_socket.hpp"

namespace fr_client_library
{
inline constexpr int kStopCommandId = 102;

// "/f/bIII<cnt>III<cmd_id>III<len>III<content>III/b/f"
std::string encodeInstantFrame(int cnt, int cmd_id, std::string_view content);
// Exact SDK 3.8.4 STOP frame: "/f/bIII44III102III4IIISTOPIII/b/f"
std::string encodeStopFrame();

struct InstantFrame
{
  int cnt = 0;
  int cmd_id = 0;
  std::string content;
};

// Reassembles /f/b...III/b/f frames from an arbitrary TCP byte stream.
class InstantFrameParser
{
public:
  void feed(const char * data, std::size_t size, std::vector<InstantFrame> & out);
  void clear() { buf_.clear(); }

private:
  std::string buf_;
};

enum class InstantStatus
{
  Ok,
  Timeout,
  Disconnected,
};

class InstantChannel
{
public:
  explicit InstantChannel(std::string ip, uint16_t port = 8080);

  bool connect(std::chrono::milliseconds timeout);
  void close();
  bool connected() const { return sock_.isOpen(); }

  // Sends STOP and waits up to `timeout` for its reply (cmd_id == 102).
  // Closes the connection on Timeout or Disconnected.
  InstantStatus sendStop(std::chrono::milliseconds timeout);

private:
  InstantStatus fail(InstantStatus status);

  std::string ip_;
  uint16_t port_;
  TcpSocket sock_;
  InstantFrameParser parser_;
};

}  // namespace fr_client_library
