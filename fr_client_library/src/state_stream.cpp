#include "fr_client_library/state_stream.hpp"

#include <algorithm>

namespace fr_client_library
{
namespace
{
using Clock = std::chrono::steady_clock;
}  // namespace

StateStream::StateStream(std::string ip, uint16_t port)
: ip_(std::move(ip)), port_(port)
{
}

bool StateStream::connect(std::chrono::milliseconds timeout)
{
  parser_.clear();
  return sock_.connect(ip_, port_, timeout);
}

void StateStream::close()
{
  sock_.close();
}

StreamStatus StateStream::readNext(RobotState & out, std::chrono::milliseconds timeout)
{
  if (!sock_.isOpen()) {
    return StreamStatus::Disconnected;
  }
  if (parser_.pop(out)) {
    return StreamStatus::Ok;
  }

  const auto deadline = Clock::now() + std::max(std::chrono::milliseconds(0), timeout);
  char buf[kMaxStateFrameSize];
  bool first = true;

  for (;;) {
    const auto now = Clock::now();
    if (!first && now >= deadline) {
      return StreamStatus::Timeout;
    }
    first = false;

    const auto left = std::max(
      std::chrono::milliseconds(0),
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now));
    const ssize_t n = sock_.recvSome(buf, sizeof(buf), left);
    if (n < 0) {
      sock_.close();
      return StreamStatus::Disconnected;
    }
    if (n > 0) {
      parser_.feed(buf, static_cast<std::size_t>(n));
      if (parser_.pop(out)) {
        return StreamStatus::Ok;
      }
    }
    if (Clock::now() >= deadline) {
      return StreamStatus::Timeout;
    }
  }
}

}  // namespace fr_client_library
