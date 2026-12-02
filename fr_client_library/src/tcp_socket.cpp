#include "fr_client_library/tcp_socket.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>

namespace fr_client_library
{
namespace
{
using Clock = std::chrono::steady_clock;

int clampTimeoutMs(Clock::time_point deadline)
{
  const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now());
  return left.count() > 0 ? static_cast<int>(left.count()) : 0;
}

void drainFd(int fd)
{
  if (fd < 0) {
    return;
  }
  uint64_t val = 0;
  while (::read(fd, &val, sizeof(val)) > 0) {}
}
}  // namespace

TcpSocket::TcpSocket()
: wake_fd_(::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC))
{
}

TcpSocket::~TcpSocket()
{
  close();
  if (wake_fd_ >= 0) {
    ::close(wake_fd_);
    wake_fd_ = -1;
  }
}

bool TcpSocket::isOpen() const
{
  std::lock_guard<std::mutex> lock(mu_);
  return fd_ >= 0 && !closed_;
}

void TcpSocket::close()
{
  int fd_to_close = -1;
  {
    std::lock_guard<std::mutex> lock(mu_);
    closed_ = true;
    if (fd_ >= 0) {
      ::shutdown(fd_, SHUT_RDWR);
      if (!in_io_) {
        fd_to_close = fd_;
        fd_ = -1;
      }
    }
    if (wake_fd_ >= 0) {
      const uint64_t one = 1;
      const ssize_t ignored = ::write(wake_fd_, &one, sizeof(one));
      (void)ignored;
    }
  }
  if (fd_to_close >= 0) {
    ::close(fd_to_close);
  }
}

int TcpSocket::releaseFd()
{
  std::lock_guard<std::mutex> lock(mu_);
  if (closed_ || in_io_) {
    return -1;
  }
  const int out = fd_;
  fd_ = -1;
  return out;
}

bool TcpSocket::waitFor(int fd, short events, int timeout_ms)
{
  pollfd fds[2]{
    {fd, events, 0},
    {wake_fd_, POLLIN, 0},
  };
  const nfds_t nfds = wake_fd_ >= 0 ? 2 : 1;
  const auto deadline = Clock::now() + std::chrono::milliseconds(std::max(0, timeout_ms));
  for (;;) {
    const int wait_ms = timeout_ms <= 0 ? 0 : clampTimeoutMs(deadline);
    fds[0].revents = 0;
    fds[1].revents = 0;
    const int r = ::poll(fds, nfds, wait_ms);
    if (r < 0 && errno == EINTR) {
      continue;
    }
    if (r <= 0) {
      return false;
    }
    if (nfds == 2 && (fds[1].revents & POLLIN) != 0) {
      return false;
    }
    return (fds[0].revents & (events | POLLERR | POLLHUP | POLLNVAL)) != 0;
  }
}

void TcpSocket::finishIo(int fd)
{
  int fd_to_close = -1;
  {
    std::lock_guard<std::mutex> lock(mu_);
    in_io_ = false;
    if (closed_ && fd_ == fd && fd_ >= 0) {
      fd_to_close = fd_;
      fd_ = -1;
    }
  }
  if (fd_to_close >= 0) {
    ::close(fd_to_close);
  }
}

bool TcpSocket::connect(const std::string & ip, uint16_t port, std::chrono::milliseconds timeout)
{
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  if (::inet_pton(AF_INET, ip.c_str(), &addr.sin_addr) != 1) {
    return false;
  }

  int new_fd = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (new_fd < 0) {
    return false;
  }
  const int one = 1;
  ::setsockopt(new_fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

  int old_fd = -1;
  {
    std::lock_guard<std::mutex> lock(mu_);
    old_fd = fd_;
    fd_ = new_fd;
    closed_ = false;
    in_io_ = true;
    drainFd(wake_fd_);
  }
  if (old_fd >= 0) {
    ::close(old_fd);
  }

  bool ok = true;
  if (::connect(new_fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0) {
    const int timeout_ms = static_cast<int>(std::max<int64_t>(0, timeout.count()));
    if (errno != EINPROGRESS || !waitFor(new_fd, POLLOUT, timeout_ms)) {
      ok = false;
    } else {
      int err = 0;
      socklen_t len = sizeof(err);
      if (::getsockopt(new_fd, SOL_SOCKET, SO_ERROR, &err, &len) < 0 || err != 0) {
        ok = false;
      }
    }
  }

  int fd_to_close = -1;
  {
    std::lock_guard<std::mutex> lock(mu_);
    in_io_ = false;
    if (!ok || closed_) {
      ok = false;
      if (fd_ == new_fd) {
        fd_to_close = fd_;
        fd_ = -1;
      }
    }
  }
  if (fd_to_close >= 0) {
    ::close(fd_to_close);
  }
  return ok;
}

bool TcpSocket::sendAll(const char * data, std::size_t size, std::chrono::milliseconds timeout)
{
  int fd = -1;
  {
    std::lock_guard<std::mutex> lock(mu_);
    if (fd_ < 0 || closed_ || in_io_) {
      return false;
    }
    fd = fd_;
    in_io_ = true;
  }

  const auto deadline = Clock::now() + std::max(std::chrono::milliseconds(0), timeout);
  bool ok = true;
  while (size > 0) {
    {
      std::lock_guard<std::mutex> lock(mu_);
      if (closed_) {
        ok = false;
        break;
      }
    }
    const ssize_t n = ::send(fd, data, size, MSG_NOSIGNAL);
    if (n > 0) {
      data += n;
      size -= static_cast<std::size_t>(n);
    } else if (n < 0 && errno == EINTR) {
      continue;
    } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      const int left_ms = clampTimeoutMs(deadline);
      if (left_ms == 0 || !waitFor(fd, POLLOUT, left_ms)) {
        ok = false;
        break;
      }
    } else {
      ok = false;
      break;
    }
  }

  finishIo(fd);
  return ok;
}

ssize_t TcpSocket::recvSome(char * buf, std::size_t size, std::chrono::milliseconds timeout)
{
  int fd = -1;
  {
    std::lock_guard<std::mutex> lock(mu_);
    if (fd_ < 0 || closed_ || in_io_) {
      return -1;
    }
    fd = fd_;
    in_io_ = true;
  }

  const int timeout_ms = static_cast<int>(std::max<int64_t>(0, timeout.count()));
  ssize_t result = 0;

  // For zero-timeout non-blocking drain, try recv directly before polling.
  if (timeout_ms == 0) {
    const ssize_t n = ::recv(fd, buf, size, 0);
    if (n > 0) {
      result = n;
    } else if (n == 0) {
      result = -1;
    } else if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
      result = 0;
    } else {
      result = -1;
    }
    finishIo(fd);
    return result;
  }

  if (!waitFor(fd, POLLIN, timeout_ms)) {
    std::lock_guard<std::mutex> lock(mu_);
    result = closed_ ? -1 : 0;
  } else {
    const ssize_t n = ::recv(fd, buf, size, 0);
    if (n > 0) {
      result = n;
    } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
      std::lock_guard<std::mutex> lock(mu_);
      result = closed_ ? -1 : 0;
    } else {
      result = -1;
    }
  }

  finishIo(fd);
  return result;
}

}  // namespace fr_client_library
