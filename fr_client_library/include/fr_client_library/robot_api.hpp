// Synchronous XML-RPC client (TCP 20003) for Fairino firmware 3.8.4.
//
// Uses xmlrpc-c for XML-RPC payload encoding/decoding and libcurl over an HTTP/1.1
// persistent connection. Connection rotation (before 30 requests or 15 s server
// idle timeout) happens only between calls, with zero implicit retries.
#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "fr_client_library/software_version.hpp"

namespace fr_client_library
{
enum class ApiOutcome
{
  Ok,
  ControllerError,  // controller returned a non-zero error code
  NoResponse,       // timeout, disconnected, not connected, or invalid protocol response
};

struct ApiStatus
{
  ApiOutcome outcome = ApiOutcome::Ok;
  int code = 0;
  std::string message;

  bool ok() const { return outcome == ApiOutcome::Ok; }
};

template<typename T>
struct ApiResult
{
  ApiStatus status;
  T value{};

  bool ok() const { return status.ok(); }
};

using JointArray = std::array<double, 6>;  // degrees

struct SoftwareVersionInfo
{
  std::string robot_model;
  std::string web_version;
  std::string controller_version;
  std::optional<SoftwareVersion> parsed_version;
};

class RobotApi
{
public:
  struct Options
  {
    int max_requests_per_connection = 29;
    std::chrono::milliseconds max_idle{13000};
  };

  explicit RobotApi(std::string ip, uint16_t port = 20003);
  RobotApi(std::string ip, uint16_t port, Options options);
  ~RobotApi();

  RobotApi(const RobotApi &) = delete;
  RobotApi & operator=(const RobotApi &) = delete;

  bool connect(std::chrono::milliseconds timeout);
  void close();
  bool connected() const;

  ApiResult<SoftwareVersionInfo> getSoftwareVersion(std::chrono::milliseconds timeout);
  // State frame push period [ms] (read only: the driver never changes it).
  ApiResult<int> getRealtimeStateSamplePeriod(std::chrono::milliseconds timeout);
  ApiResult<double> getTargetPayload(std::chrono::milliseconds timeout);
  ApiResult<std::array<double, 3>> getTargetPayloadCog(std::chrono::milliseconds timeout);
  ApiResult<std::array<double, 6>> getTcpOffset(std::chrono::milliseconds timeout);

  ApiStatus servoMoveStart(std::chrono::milliseconds timeout);
  ApiStatus servoJ(
    const JointArray & q_deg, int cmd_t_ms, std::chrono::milliseconds timeout);
  ApiStatus servoMoveEnd(std::chrono::milliseconds timeout);

  ApiStatus resetAllError(std::chrono::milliseconds timeout);

  ApiStatus actGripper(int index, std::chrono::milliseconds timeout);
  ApiStatus moveGripper(
    int index, int pos_pct, int vel_pct, int force_pct, int max_time_ms,
    std::chrono::milliseconds timeout);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace fr_client_library
