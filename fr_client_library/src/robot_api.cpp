#include "fr_client_library/robot_api.hpp"

#include <curl/curl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <xmlrpc-c/base.hpp>
#include <xmlrpc-c/xml.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <mutex>
#include <vector>

#include "fr_client_library/tcp_socket.hpp"

namespace fr_client_library
{
namespace
{
using Clock = std::chrono::steady_clock;

void ensureCurlGlobalInit()
{
  static const bool initialized = []() {
      return ::curl_global_init(CURL_GLOBAL_DEFAULT) == CURLE_OK;
    }();
  (void)initialized;
}

ApiStatus makeNoResponse(std::string message)
{
  return ApiStatus{ApiOutcome::NoResponse, 0, std::move(message)};
}

ApiStatus makeControllerError(int code)
{
  return ApiStatus{ApiOutcome::ControllerError, code, {}};
}

std::string toLower(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  return s;
}

bool extractDouble(const xmlrpc_c::value & v, double & out)
{
  if (v.type() == xmlrpc_c::value::TYPE_DOUBLE) {
    out = xmlrpc_c::value_double(v);
    return std::isfinite(out);
  }
  if (v.type() == xmlrpc_c::value::TYPE_INT) {
    out = static_cast<double>(static_cast<int>(xmlrpc_c::value_int(v)));
    return true;
  }
  return false;
}

size_t writeBodyCallback(char * ptr, size_t size, size_t nmemb, void * userdata)
{
  const size_t total = size * nmemb;
  auto * out = static_cast<std::string *>(userdata);
  out->append(ptr, total);
  return total;
}

size_t headerLineCallback(char * buffer, size_t size, size_t nitems, void * userdata)
{
  const size_t total = size * nitems;
  auto * saw_close = static_cast<bool *>(userdata);
  const std::string line = toLower(std::string(buffer, total));
  const auto colon = line.find(':');
  if (colon != std::string::npos) {
    const std::string name = line.substr(0, colon);
    if (name.find("connection") != std::string::npos) {
      const std::string val = line.substr(colon + 1);
      if (val.find("close") != std::string::npos) {
        *saw_close = true;
      }
    }
  }
  return total;
}
}  // namespace

struct RobotApi::Impl
{
  std::string ip;
  uint16_t port = 20003;
  Options options;
  std::string url;

  mutable std::mutex state_mu;
  bool configured = false;
  bool closed = false;
  bool in_call = false;
  TcpSocket connect_sock;
  CURL * easy = nullptr;
  curl_slist * headers = nullptr;
  int pending_fd = -1;
  int active_fd = -1;
  int requests_on_conn = 0;
  bool saw_connection_close = false;
  Clock::time_point last_activity{};

  Impl(std::string ip_in, uint16_t port_in, Options opt)
  : ip(std::move(ip_in)),
    port(port_in),
    options(opt),
    url("http://" + ip + ":" + std::to_string(port) + "/RPC2")
  {
    ensureCurlGlobalInit();
    headers = ::curl_slist_append(headers, "Content-Type: text/xml");
    headers = ::curl_slist_append(headers, "Expect:");
  }

  ~Impl()
  {
    close();
    if (headers != nullptr) {
      ::curl_slist_free_all(headers);
      headers = nullptr;
    }
  }

  static curl_socket_t openSocketCallback(
    void * clientp, curlsocktype purpose, struct curl_sockaddr * /*address*/)
  {
    auto * self = static_cast<Impl *>(clientp);
    if (purpose != CURLSOCKTYPE_IPCXN) {
      return CURL_SOCKET_BAD;
    }
    std::lock_guard<std::mutex> lock(self->state_mu);
    if (self->closed || self->pending_fd < 0) {
      return CURL_SOCKET_BAD;  // forbid implicit reconnect / resend
    }
    const int fd = self->pending_fd;
    self->pending_fd = -1;
    self->active_fd = fd;
    return static_cast<curl_socket_t>(fd);
  }

  static int sockoptCallback(
    void * /*clientp*/, curl_socket_t /*curlfd*/, curlsocktype /*purpose*/)
  {
    return CURL_SOCKOPT_ALREADY_CONNECTED;
  }

  static int closeSocketCallback(void * clientp, curl_socket_t item)
  {
    auto * self = static_cast<Impl *>(clientp);
    {
      std::lock_guard<std::mutex> lock(self->state_mu);
      if (self->active_fd == static_cast<int>(item)) {
        self->active_fd = -1;
      }
    }
    ::close(item);
    return 0;
  }

  void destroyEasy()
  {
    CURL * old_easy = nullptr;
    int leftover_fd = -1;
    {
      std::lock_guard<std::mutex> lock(state_mu);
      old_easy = easy;
      easy = nullptr;
      leftover_fd = pending_fd;
      pending_fd = -1;
      requests_on_conn = 0;
      saw_connection_close = false;
    }
    if (old_easy != nullptr) {
      ::curl_easy_cleanup(old_easy);
    }
    if (leftover_fd >= 0) {
      ::close(leftover_fd);
    }
  }

  bool openConnection(std::chrono::milliseconds timeout)
  {
    destroyEasy();
    if (!connect_sock.connect(ip, port, timeout)) {
      return false;
    }
    const int fd = connect_sock.releaseFd();
    if (fd < 0) {
      return false;
    }

    CURL * handle = ::curl_easy_init();
    if (handle == nullptr) {
      ::close(fd);
      return false;
    }

    ::curl_easy_setopt(handle, CURLOPT_URL, url.c_str());
    ::curl_easy_setopt(handle, CURLOPT_POST, 1L);
    ::curl_easy_setopt(handle, CURLOPT_HTTP_VERSION, CURL_HTTP_VERSION_1_1);
    ::curl_easy_setopt(handle, CURLOPT_NOSIGNAL, 1L);
    ::curl_easy_setopt(handle, CURLOPT_TCP_NODELAY, 1L);
    ::curl_easy_setopt(handle, CURLOPT_HTTPHEADER, headers);
    ::curl_easy_setopt(handle, CURLOPT_OPENSOCKETFUNCTION, &Impl::openSocketCallback);
    ::curl_easy_setopt(handle, CURLOPT_OPENSOCKETDATA, this);
    ::curl_easy_setopt(handle, CURLOPT_SOCKOPTFUNCTION, &Impl::sockoptCallback);
    ::curl_easy_setopt(handle, CURLOPT_SOCKOPTDATA, this);
    ::curl_easy_setopt(handle, CURLOPT_CLOSESOCKETFUNCTION, &Impl::closeSocketCallback);
    ::curl_easy_setopt(handle, CURLOPT_CLOSESOCKETDATA, this);

    bool abort_open = false;
    {
      std::lock_guard<std::mutex> lock(state_mu);
      if (closed) {
        abort_open = true;
      } else {
        easy = handle;
        pending_fd = fd;
        active_fd = -1;
        requests_on_conn = 0;
        saw_connection_close = false;
        last_activity = Clock::now();
      }
    }
    if (abort_open) {
      ::curl_easy_cleanup(handle);
      ::close(fd);
      return false;
    }
    return true;
  }

  bool connect(std::chrono::milliseconds timeout)
  {
    {
      std::lock_guard<std::mutex> lock(state_mu);
      if (in_call) {
        return false;
      }
      closed = false;
      configured = false;
    }
    if (!openConnection(timeout)) {
      return false;
    }
    std::lock_guard<std::mutex> lock(state_mu);
    if (closed) {
      return false;
    }
    configured = true;
    return true;
  }

  void close()
  {
    CURL * old_easy = nullptr;
    int leftover_fd = -1;
    {
      std::lock_guard<std::mutex> lock(state_mu);
      configured = false;
      closed = true;
      connect_sock.close();
      if (active_fd >= 0) {
        ::shutdown(active_fd, SHUT_RDWR);
      }
      if (!in_call) {
        old_easy = easy;
        easy = nullptr;
        leftover_fd = pending_fd;
        pending_fd = -1;
        requests_on_conn = 0;
        saw_connection_close = false;
      }
    }
    if (old_easy != nullptr) {
      ::curl_easy_cleanup(old_easy);
    }
    if (leftover_fd >= 0) {
      ::close(leftover_fd);
    }
  }

  bool connected() const
  {
    std::lock_guard<std::mutex> lock(state_mu);
    return configured && !closed;
  }

  ApiStatus call(
    const std::string & method, const xmlrpc_c::paramList & params,
    std::chrono::milliseconds timeout, xmlrpc_c::value & result)
  {
    const auto deadline = Clock::now() + std::max(std::chrono::milliseconds(1), timeout);

    std::string request_xml;
    try {
      xmlrpc_c::xml::generateCall(method, params, &request_xml);
    } catch (const std::exception & e) {
      return makeNoResponse(e.what());
    }

    bool need_rotate = false;
    {
      std::lock_guard<std::mutex> lock(state_mu);
      if (!configured || closed || in_call) {
        return makeNoResponse("not connected");
      }
      in_call = true;
      const auto idle = Clock::now() - last_activity;
      need_rotate = (easy == nullptr) || saw_connection_close ||
        (requests_on_conn >= options.max_requests_per_connection) ||
        (idle > options.max_idle);
    }

    auto clear_in_call = [&]() {
        bool need_cleanup = false;
        {
          std::lock_guard<std::mutex> lock(state_mu);
          in_call = false;
          need_cleanup = closed;
        }
        if (need_cleanup) {
          destroyEasy();
        }
      };

    if (need_rotate) {
      const auto rem = std::max(
        std::chrono::milliseconds(1),
        std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()));
      if (!openConnection(rem)) {
        clear_in_call();
        return makeNoResponse("failed to open HTTP connection");
      }
    }

    CURL * handle = nullptr;
    {
      std::lock_guard<std::mutex> lock(state_mu);
      handle = closed ? nullptr : easy;
    }
    if (handle == nullptr) {
      clear_in_call();
      return makeNoResponse("closed");
    }

    const long rem_ms = std::max<long>(
      1L, std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now()).count());
    std::string response_xml;
    bool saw_close = false;

    ::curl_easy_setopt(handle, CURLOPT_POSTFIELDS, request_xml.data());
    ::curl_easy_setopt(handle, CURLOPT_POSTFIELDSIZE, static_cast<long>(request_xml.size()));
    ::curl_easy_setopt(handle, CURLOPT_TIMEOUT_MS, rem_ms);
    ::curl_easy_setopt(handle, CURLOPT_WRITEFUNCTION, &writeBodyCallback);
    ::curl_easy_setopt(handle, CURLOPT_WRITEDATA, &response_xml);
    ::curl_easy_setopt(handle, CURLOPT_HEADERFUNCTION, &headerLineCallback);
    ::curl_easy_setopt(handle, CURLOPT_HEADERDATA, &saw_close);

    const CURLcode rc = ::curl_easy_perform(handle);
    if (rc != CURLE_OK) {
      destroyEasy();
      clear_in_call();
      return makeNoResponse(::curl_easy_strerror(rc));
    }

    long http_code = 0;
    ::curl_easy_getinfo(handle, CURLINFO_RESPONSE_CODE, &http_code);
    if (http_code != 200) {
      destroyEasy();
      clear_in_call();
      return makeNoResponse("unexpected HTTP status " + std::to_string(http_code));
    }

    {
      std::lock_guard<std::mutex> lock(state_mu);
      ++requests_on_conn;
      last_activity = Clock::now();
      saw_connection_close = saw_close;
    }

    xmlrpc_c::rpcOutcome outcome;
    try {
      xmlrpc_c::xml::parseResponse(response_xml, &outcome);
    } catch (const std::exception & e) {
      destroyEasy();
      clear_in_call();
      return makeNoResponse(std::string("XML-RPC parse error: ") + e.what());
    }

    if (!outcome.succeeded()) {
      const auto fault = outcome.getFault();
      destroyEasy();
      clear_in_call();
      return makeNoResponse("XML-RPC fault: " + fault.getDescription());
    }

    result = outcome.getResult();
    clear_in_call();
    return ApiStatus{};
  }

  ApiStatus callInt(
    const std::string & method, const xmlrpc_c::paramList & params,
    std::chrono::milliseconds timeout)
  {
    xmlrpc_c::value result;
    const ApiStatus st = call(method, params, timeout, result);
    if (!st.ok()) {
      return st;
    }
    if (result.type() != xmlrpc_c::value::TYPE_INT) {
      destroyEasy();
      return makeNoResponse(method + ": expected int result");
    }
    const int errcode = xmlrpc_c::value_int(result);
    return errcode == 0 ? ApiStatus{} : makeControllerError(errcode);
  }

  ApiStatus callArray(
    const std::string & method, const xmlrpc_c::paramList & params,
    std::chrono::milliseconds timeout, xmlrpc_c::carray & rest)
  {
    xmlrpc_c::value result;
    const ApiStatus st = call(method, params, timeout, result);
    if (!st.ok()) {
      return st;
    }
    if (result.type() != xmlrpc_c::value::TYPE_ARRAY) {
      destroyEasy();
      return makeNoResponse(method + ": expected array result");
    }
    const auto arr = xmlrpc_c::value_array(result).vectorValueValue();
    if (arr.empty() || arr[0].type() != xmlrpc_c::value::TYPE_INT) {
      destroyEasy();
      return makeNoResponse(method + ": expected [errcode, ...]");
    }
    const int errcode = xmlrpc_c::value_int(arr[0]);
    if (errcode != 0) {
      return makeControllerError(errcode);
    }
    rest.assign(arr.begin() + 1, arr.end());
    return ApiStatus{};
  }

  ApiStatus callDoubles(
    const std::string & method, std::size_t n, std::chrono::milliseconds timeout,
    std::vector<double> & out)
  {
    xmlrpc_c::paramList params;
    params.addc(1);  // flag = 1 (non-blocking, SDK default)
    xmlrpc_c::carray rest;
    const ApiStatus st = callArray(method, params, timeout, rest);
    if (!st.ok()) {
      return st;
    }
    if (rest.size() != n) {
      destroyEasy();
      return makeNoResponse(method + ": unexpected array length");
    }
    out.clear();
    out.reserve(n);
    for (const auto & item : rest) {
      double v = 0.0;
      if (!extractDouble(item, v)) {
        destroyEasy();
        return makeNoResponse(method + ": expected numeric element");
      }
      out.push_back(v);
    }
    return ApiStatus{};
  }
};

RobotApi::RobotApi(std::string ip, uint16_t port)
: RobotApi(std::move(ip), port, Options{})
{
}

RobotApi::RobotApi(std::string ip, uint16_t port, Options options)
: impl_(std::make_unique<Impl>(std::move(ip), port, options))
{
}

RobotApi::~RobotApi() = default;

bool RobotApi::connect(std::chrono::milliseconds timeout)
{
  return impl_->connect(timeout);
}

void RobotApi::close()
{
  impl_->close();
}

bool RobotApi::connected() const
{
  return impl_->connected();
}

ApiResult<SoftwareVersionInfo> RobotApi::getSoftwareVersion(std::chrono::milliseconds timeout)
{
  ApiResult<SoftwareVersionInfo> r;
  xmlrpc_c::carray rest;
  r.status = impl_->callArray("GetSoftwareVersion", xmlrpc_c::paramList{}, timeout, rest);
  if (!r.ok()) {
    return r;
  }
  if (rest.size() < 3 ||
    rest[0].type() != xmlrpc_c::value::TYPE_STRING ||
    rest[1].type() != xmlrpc_c::value::TYPE_STRING ||
    rest[2].type() != xmlrpc_c::value::TYPE_STRING)
  {
    impl_->destroyEasy();
    r.status = makeNoResponse("GetSoftwareVersion: expected 3 strings");
    return r;
  }
  r.value.robot_model = xmlrpc_c::value_string(rest[0]);
  r.value.web_version = xmlrpc_c::value_string(rest[1]);
  r.value.controller_version = xmlrpc_c::value_string(rest[2]);
  r.value.parsed_version = parseSoftwareVersion(r.value.web_version);
  return r;
}

ApiResult<int> RobotApi::getRealtimeStateSamplePeriod(std::chrono::milliseconds timeout)
{
  ApiResult<int> r;
  xmlrpc_c::carray rest;
  r.status = impl_->callArray(
    "GetRobotRealtimeStateSamplePeriod", xmlrpc_c::paramList{}, timeout, rest);
  if (!r.ok()) {
    return r;
  }
  if (rest.size() != 1 || rest[0].type() != xmlrpc_c::value::TYPE_INT) {
    impl_->destroyEasy();
    r.status = makeNoResponse("GetRobotRealtimeStateSamplePeriod: expected [errcode, period]");
    return r;
  }
  r.value = xmlrpc_c::value_int(rest[0]);
  return r;
}

ApiResult<double> RobotApi::getTargetPayload(std::chrono::milliseconds timeout)
{
  ApiResult<double> r;
  std::vector<double> v;
  r.status = impl_->callDoubles("GetTargetPayload", 1, timeout, v);
  if (r.ok()) {
    r.value = v[0];
  }
  return r;
}

ApiResult<std::array<double, 3>> RobotApi::getTargetPayloadCog(std::chrono::milliseconds timeout)
{
  ApiResult<std::array<double, 3>> r;
  std::vector<double> v;
  r.status = impl_->callDoubles("GetTargetPayloadCog", 3, timeout, v);
  if (r.ok()) {
    std::copy_n(v.begin(), 3, r.value.begin());
  }
  return r;
}

ApiResult<std::array<double, 6>> RobotApi::getTcpOffset(std::chrono::milliseconds timeout)
{
  ApiResult<std::array<double, 6>> r;
  std::vector<double> v;
  r.status = impl_->callDoubles("GetTCPOffset", 6, timeout, v);
  if (r.ok()) {
    std::copy_n(v.begin(), 6, r.value.begin());
  }
  return r;
}

ApiStatus RobotApi::servoMoveStart(std::chrono::milliseconds timeout)
{
  return impl_->callInt("ServoMoveStart", xmlrpc_c::paramList{}, timeout);
}

ApiStatus RobotApi::servoJ(
  const JointArray & q_deg, int cmd_t_ms, std::chrono::milliseconds timeout)
{
  const double no_ext[4] = {0.0, 0.0, 0.0, 0.0};
  xmlrpc_c::paramList params;
  params.add(xmlrpc_c::arrayValueSlice(q_deg.begin(), q_deg.end()));
  params.add(xmlrpc_c::arrayValueArray(no_ext, 4));
  params.addc(0.0);                                // acc
  params.addc(0.0);                                // vel
  params.addc(static_cast<double>(cmd_t_ms) / 1000.0);  // cmdT [s]
  params.addc(0.0);                                // filterT
  params.addc(0.0);                                // gain
  params.addc(0);                                  // id
  return impl_->callInt("ServoJ", params, timeout);
}

ApiStatus RobotApi::servoMoveEnd(std::chrono::milliseconds timeout)
{
  return impl_->callInt("ServoMoveEnd", xmlrpc_c::paramList{}, timeout);
}

ApiStatus RobotApi::resetAllError(std::chrono::milliseconds timeout)
{
  return impl_->callInt("ResetAllError", xmlrpc_c::paramList{}, timeout);
}

ApiStatus RobotApi::actGripper(int index, std::chrono::milliseconds timeout)
{
  xmlrpc_c::paramList params;
  params.addc(index);
  params.addc(1);
  return impl_->callInt("ActGripper", params, timeout);
}

ApiStatus RobotApi::moveGripper(
  int index, int pos_pct, int vel_pct, int force_pct, int max_time_ms,
  std::chrono::milliseconds timeout)
{
  xmlrpc_c::paramList params;
  params.addc(index);
  params.addc(pos_pct);
  params.addc(vel_pct);
  params.addc(force_pct);
  params.addc(max_time_ms);
  params.addc(1);    // block = 1 (required on PGI-140)
  params.addc(0);    // type = 0 (parallel)
  params.addc(0.0);  // rotNum
  params.addc(0);    // rotVel
  params.addc(0);    // rotTorque
  return impl_->callInt("MoveGripper", params, timeout);
}

}  // namespace fr_client_library
