// Interruptible non-blocking IPv4 TCP socket helper.
//
// I/O methods run on one thread while close() may be called concurrently from another
// thread (e.g. during shutdown) to wake any blocked poll() immediately without fd reuse races.
// A second I/O call while one is in progress is rejected like a disconnect (false / -1).
#pragma once

#include <sys/types.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>

namespace fr_client_library
{
class TcpSocket
{
public:
  TcpSocket();
  ~TcpSocket();
  TcpSocket(const TcpSocket &) = delete;
  TcpSocket & operator=(const TcpSocket &) = delete;

  bool connect(const std::string & ip, uint16_t port, std::chrono::milliseconds timeout);
  void close();
  bool isOpen() const;

  // Transfers socket ownership to the caller (returns -1 if not open).
  int releaseFd();

  bool sendAll(const char * data, std::size_t size, std::chrono::milliseconds timeout);

  // >0: bytes read, 0: timeout elapsed, -1: peer closed, error, or closed locally.
  ssize_t recvSome(char * buf, std::size_t size, std::chrono::milliseconds timeout);

private:
  bool waitFor(int fd, short events, int timeout_ms);
  void finishIo(int fd);

  mutable std::mutex mu_;
  int fd_ = -1;
  int wake_fd_ = -1;
  bool in_io_ = false;
  bool closed_ = false;
};

}  // namespace fr_client_library
