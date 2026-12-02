#include "fr_client_library/instant_channel.hpp"

#include <algorithm>

namespace fr_client_library
{
namespace
{
using Clock = std::chrono::steady_clock;

constexpr char kSep[] = "III";
constexpr char kHead[] = "/f/b";
constexpr char kTail[] = "/b/f";
constexpr std::size_t kMaxContent = 4096;

enum class Parse { Ok, Incomplete, Bad };

Parse matchLiteral(const std::string & buf, std::size_t pos, std::string_view lit)
{
  for (std::size_t i = 0; i < lit.size(); ++i) {
    if (pos + i >= buf.size()) {
      return Parse::Incomplete;
    }
    if (buf[pos + i] != lit[i]) {
      return Parse::Bad;
    }
  }
  return Parse::Ok;
}

Parse readNumber(const std::string & buf, std::size_t & pos, int & value)
{
  std::size_t i = pos;
  long v = 0;
  while (i < buf.size() && buf[i] >= '0' && buf[i] <= '9') {
    v = v * 10 + (buf[i] - '0');
    if (++i - pos > 9) {
      return Parse::Bad;
    }
  }
  if (i == pos) {
    return i >= buf.size() ? Parse::Incomplete : Parse::Bad;
  }
  const Parse sep = matchLiteral(buf, i, kSep);
  if (sep != Parse::Ok) {
    return sep;
  }
  value = static_cast<int>(v);
  pos = i + 3;
  return Parse::Ok;
}

Parse parseFrame(const std::string & buf, InstantFrame & frame, std::size_t & consumed)
{
  std::size_t pos = 4;
  int len = 0;
  Parse r = matchLiteral(buf, pos, kSep);
  if (r != Parse::Ok) {
    return r;
  }
  pos += 3;
  if ((r = readNumber(buf, pos, frame.cnt)) != Parse::Ok) { return r; }
  if ((r = readNumber(buf, pos, frame.cmd_id)) != Parse::Ok) { return r; }
  if ((r = readNumber(buf, pos, len)) != Parse::Ok) { return r; }
  if (len < 0 || static_cast<std::size_t>(len) > kMaxContent) {
    return Parse::Bad;
  }
  const std::size_t content_end = pos + static_cast<std::size_t>(len);
  if (buf.size() < content_end) {
    return Parse::Incomplete;
  }
  frame.content = buf.substr(pos, static_cast<std::size_t>(len));
  r = matchLiteral(buf, content_end, std::string(kSep) + kTail);
  if (r != Parse::Ok) {
    return r;
  }
  consumed = content_end + 3 + 4;
  return Parse::Ok;
}
}  // namespace

std::string encodeInstantFrame(int cnt, int cmd_id, std::string_view content)
{
  std::string out;
  out.reserve(32 + content.size());
  out += kHead;
  out += kSep;
  out += std::to_string(cnt);
  out += kSep;
  out += std::to_string(cmd_id);
  out += kSep;
  out += std::to_string(content.size());
  out += kSep;
  out.append(content.data(), content.size());
  out += kSep;
  out += kTail;
  return out;
}

std::string encodeStopFrame()
{
  // SDK 3.8.4 writes STOP's counter as the literal 44.
  return encodeInstantFrame(44, kStopCommandId, "STOP");
}

void InstantFrameParser::feed(const char * data, std::size_t size, std::vector<InstantFrame> & out)
{
  buf_.append(data, size);
  for (;;) {
    const std::size_t head = buf_.find(kHead);
    if (head == std::string::npos) {
      buf_.erase(0, buf_.size() > 3 ? buf_.size() - 3 : 0);
      return;
    }
    buf_.erase(0, head);
    InstantFrame frame;
    std::size_t consumed = 0;
    switch (parseFrame(buf_, frame, consumed)) {
      case Parse::Incomplete:
        return;
      case Parse::Bad:
        buf_.erase(0, 1);
        break;
      case Parse::Ok:
        out.push_back(std::move(frame));
        buf_.erase(0, consumed);
        break;
    }
  }
}

InstantChannel::InstantChannel(std::string ip, uint16_t port)
: ip_(std::move(ip)), port_(port)
{
}

bool InstantChannel::connect(std::chrono::milliseconds timeout)
{
  parser_.clear();
  return sock_.connect(ip_, port_, timeout);
}

void InstantChannel::close()
{
  sock_.close();
}

InstantStatus InstantChannel::fail(InstantStatus status)
{
  sock_.close();
  return status;
}

InstantStatus InstantChannel::sendStop(std::chrono::milliseconds timeout)
{
  if (!sock_.isOpen()) {
    return InstantStatus::Disconnected;
  }

  const auto deadline = Clock::now() + std::max(std::chrono::milliseconds(0), timeout);
  const auto remaining = [&]() {
      const auto left =
        std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now());
      return left.count() > 0 ? left : std::chrono::milliseconds(0);
    };

  char buf[512];
  parser_.clear();
  for (;;) {
    const ssize_t n = sock_.recvSome(buf, sizeof(buf), std::chrono::milliseconds(0));
    if (n < 0) {
      return fail(InstantStatus::Disconnected);
    }
    if (n == 0) {
      break;
    }
  }

  const std::string frame = encodeStopFrame();
  if (!sock_.sendAll(frame.data(), frame.size(), remaining())) {
    return fail(Clock::now() >= deadline ? InstantStatus::Timeout : InstantStatus::Disconnected);
  }

  std::vector<InstantFrame> replies;
  bool first = true;
  for (;;) {
    const auto now = Clock::now();
    if (!first && now >= deadline) {
      return fail(InstantStatus::Timeout);
    }
    first = false;

    const ssize_t n = sock_.recvSome(buf, sizeof(buf), remaining());
    if (n < 0) {
      return fail(InstantStatus::Disconnected);
    }
    if (n > 0) {
      replies.clear();
      parser_.feed(buf, static_cast<std::size_t>(n), replies);
      for (const auto & reply : replies) {
        if (reply.cmd_id == kStopCommandId) {
          return InstantStatus::Ok;
        }
      }
    }
    if (Clock::now() >= deadline) {
      return fail(InstantStatus::Timeout);
    }
  }
}

}  // namespace fr_client_library
