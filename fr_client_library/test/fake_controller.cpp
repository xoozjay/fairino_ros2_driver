#include "fake_controller.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <unistd.h>
#include <xmlrpc-c/base.hpp>
#include <xmlrpc-c/xml.hpp>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <charconv>
#include <condition_variable>
#include <cstring>
#include <map>
#include <mutex>
#include <stdexcept>
#include <thread>

#include "fr_client_library/instant_channel.hpp"

namespace fr_client_library
{
namespace
{
using Clock = std::chrono::steady_clock;

int createListenSocket(uint16_t requested_port, uint16_t & bound_port)
{
  const int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd < 0) {
    throw std::runtime_error("FakeController: socket() failed");
  }
  const int one = 1;
  ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = htons(requested_port);
  if (::bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
    ::close(fd);
    throw std::runtime_error("FakeController: bind() failed");
  }
  socklen_t len = sizeof(addr);
  if (::getsockname(fd, reinterpret_cast<sockaddr *>(&addr), &len) != 0) {
    ::close(fd);
    throw std::runtime_error("FakeController: getsockname() failed");
  }
  if (::listen(fd, 8) != 0) {
    ::close(fd);
    throw std::runtime_error("FakeController: listen() failed");
  }
  bound_port = ntohs(addr.sin_port);
  return fd;
}

int acceptClient(int listen_fd)
{
  const int fd = ::accept4(listen_fd, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
  if (fd >= 0) {
    const int one = 1;
    ::setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
  }
  return fd;
}

bool sendAllFd(int fd, const char * data, std::size_t size)
{
  while (size > 0) {
    const ssize_t n = ::send(fd, data, size, MSG_NOSIGNAL);
    if (n > 0) {
      data += n;
      size -= static_cast<std::size_t>(n);
    } else if (n < 0 && errno == EINTR) {
      continue;
    } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      pollfd p{fd, POLLOUT, 0};
      if (::poll(&p, 1, 1000) <= 0) {
        return false;
      }
    } else {
      return false;
    }
  }
  return true;
}

std::string toLower(std::string s)
{
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  return s;
}

bool parseHttpRequest(std::string & buf, std::string & body_out)
{
  const auto header_end = buf.find("\r\n\r\n");
  if (header_end == std::string::npos) {
    return false;
  }
  const std::string headers = toLower(buf.substr(0, header_end));
  std::size_t content_length = 0;
  const std::string key = "content-length:";
  const auto pos = headers.find(key);
  if (pos != std::string::npos) {
    std::size_t v = pos + key.size();
    while (v < headers.size() && (headers[v] == ' ' || headers[v] == '\t')) {
      ++v;
    }
    const auto eol = headers.find("\r\n", v);
    const std::string num = headers.substr(v, eol == std::string::npos ? eol : eol - v);
    std::from_chars(num.data(), num.data() + num.size(), content_length);
  }
  if (buf.size() < header_end + 4 + content_length) {
    return false;
  }
  body_out = buf.substr(header_end + 4, content_length);
  buf.erase(0, header_end + 4 + content_length);
  return true;
}

std::string buildHttpResponse(const std::string & body, bool close_conn)
{
  std::string out = "HTTP/1.1 200 OK\r\n"
    "Content-type: text/xml; charset=utf-8\r\n"
    "Content-length: " + std::to_string(body.size()) + "\r\n";
  if (close_conn) {
    out += "Connection: close\r\n";
  } else {
    out += "Connection: Keep-Alive\r\nKeep-Alive: timeout=15, max=30\r\n";
  }
  out += "Server: Xmlrpc-c_Abyss/1.54.5\r\n\r\n";
  out += body;
  return out;
}

bool isPeerDisconnected(int fd)
{
  char c = 0;
  const ssize_t n = ::recv(fd, &c, 1, MSG_PEEK);
  if (n == 0) {
    return true;
  }
  if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
    return true;
  }
  return false;
}
}  // namespace

struct FakeController::Impl
{
  Options options;
  int wake_fd = -1;
  int state_listen_fd = -1;
  int rpc_listen_fd = -1;
  int instant_listen_fd = -1;
  uint16_t state_port = 0;
  uint16_t rpc_port = 0;
  uint16_t instant_port = 0;

  std::atomic<bool> stop{false};
  std::mutex stop_mu;
  std::condition_variable stop_cv;

  // 20004 state server state
  mutable std::mutex state_mu;
  RawStateFrame raw_state{};
  std::size_t frame_size = kStateFrame384Size;
  uint8_t next_frame_cnt = 1;
  int active_state_fd = -1;
  std::vector<int> idle_state_fds;

  // 20003 RPC server state
  mutable std::mutex rpc_mu;
  std::string robot_model = "FR5-V1-002(V6.0)";
  std::string web_version = "v3.8.4.2";
  std::string controller_version = "V3.8.15-QX";
  double payload_kg = 1.5;
  std::array<double, 3> payload_cog{0.0, 0.0, 45.0};
  std::array<double, 6> tcp_offset{0.0, 0.0, 120.0, 0.0, 0.0, 0.0};
  std::map<std::string, int> method_errors;
  std::map<std::string, std::chrono::milliseconds> method_delays;
  bool force_next_close = false;
  bool drop_next_rpc = false;
  std::size_t rpc_connections = 0;
  std::map<std::string, std::size_t> call_counts;
  std::vector<ServoJCall> servo_j_calls;
  std::vector<ActGripperCall> act_gripper_calls;
  std::vector<MoveGripperCall> move_gripper_calls;

  // 8080 instant server state
  mutable std::mutex instant_mu;
  bool instant_reply_enabled = true;
  std::chrono::milliseconds instant_reply_delay{0};
  std::size_t stops = 0;

  std::thread state_thread;
  std::thread rpc_thread;
  std::thread instant_thread;

  explicit Impl(Options opt)
  : options(opt),
    wake_fd(::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC))
  {
    frame_size = options.state_frame_size;
    raw_state.frame_head = kStateFrameMagic;
    raw_state.robot_state = 1;
    raw_state.rbtEnableState = 1;

    state_listen_fd = createListenSocket(options.state_port, state_port);
    rpc_listen_fd = createListenSocket(options.rpc_port, rpc_port);
    instant_listen_fd = createListenSocket(options.instant_port, instant_port);

    state_thread = std::thread(&Impl::runStateServer, this);
    rpc_thread = std::thread(&Impl::runRpcServer, this);
    instant_thread = std::thread(&Impl::runInstantServer, this);
  }

  ~Impl()
  {
    {
      std::lock_guard<std::mutex> lock(stop_mu);
      stop = true;
    }
    stop_cv.notify_all();
    if (wake_fd >= 0) {
      const uint64_t one = 1;
      const ssize_t ignored = ::write(wake_fd, &one, sizeof(one));
      (void)ignored;
    }
    if (state_thread.joinable()) { state_thread.join(); }
    if (rpc_thread.joinable()) { rpc_thread.join(); }
    if (instant_thread.joinable()) { instant_thread.join(); }

    disconnectStateClients();
    if (state_listen_fd >= 0) { ::close(state_listen_fd); }
    if (rpc_listen_fd >= 0) { ::close(rpc_listen_fd); }
    if (instant_listen_fd >= 0) { ::close(instant_listen_fd); }
    if (wake_fd >= 0) { ::close(wake_fd); }
  }

  bool sleepCancellable(std::chrono::milliseconds d)
  {
    if (d <= std::chrono::milliseconds(0)) {
      return !stop.load();
    }
    std::unique_lock<std::mutex> lock(stop_mu);
    stop_cv.wait_for(lock, d, [&]() { return stop.load(); });
    return !stop.load();
  }

  std::string buildStateFrameLocked()
  {
    raw_state.frame_head = kStateFrameMagic;
    raw_state.frame_cnt = next_frame_cnt;
    next_frame_cnt = static_cast<uint8_t>(next_frame_cnt + 1);
    raw_state.data_len = static_cast<uint16_t>(frame_size - kStateFrameOverhead);

    std::string wire(frame_size, '\0');
    const std::size_t copy_bytes = std::min(frame_size - 2, sizeof(RawStateFrame) - 2);
    std::memcpy(wire.data(), &raw_state, copy_bytes);

    uint16_t sum = 0;
    for (std::size_t i = 0; i < frame_size - 2; ++i) {
      sum = static_cast<uint16_t>(sum + static_cast<uint8_t>(wire[i]));
    }
    wire[frame_size - 2] = static_cast<char>(sum & 0xFF);
    wire[frame_size - 1] = static_cast<char>((sum >> 8) & 0xFF);
    return wire;
  }

  void pruneStateClientsLocked()
  {
    if (active_state_fd >= 0 && isPeerDisconnected(active_state_fd)) {
      ::close(active_state_fd);
      active_state_fd = -1;
    }
    auto it = idle_state_fds.begin();
    while (it != idle_state_fds.end()) {
      if (isPeerDisconnected(*it)) {
        ::close(*it);
        it = idle_state_fds.erase(it);
      } else {
        ++it;
      }
    }
    if (active_state_fd < 0 && !idle_state_fds.empty()) {
      active_state_fd = idle_state_fds.front();
      idle_state_fds.erase(idle_state_fds.begin());
    }
  }

  void pushWireToActiveState(const std::string & bytes)
  {
    int target_fd = -1;
    {
      std::lock_guard<std::mutex> lock(state_mu);
      pruneStateClientsLocked();
      target_fd = active_state_fd;
    }
    if (target_fd >= 0 && !sendAllFd(target_fd, bytes.data(), bytes.size())) {
      std::lock_guard<std::mutex> lock(state_mu);
      if (active_state_fd == target_fd) {
        ::close(active_state_fd);
        active_state_fd = -1;
        pruneStateClientsLocked();
      }
    }
  }

  void pushStateFrame()
  {
    std::string wire;
    {
      std::lock_guard<std::mutex> lock(state_mu);
      pruneStateClientsLocked();
      if (active_state_fd < 0) {
        return;
      }
      wire = buildStateFrameLocked();
    }
    pushWireToActiveState(wire);
  }

  void disconnectStateClients()
  {
    std::lock_guard<std::mutex> lock(state_mu);
    if (active_state_fd >= 0) {
      ::close(active_state_fd);
      active_state_fd = -1;
    }
    for (int fd : idle_state_fds) {
      ::close(fd);
    }
    idle_state_fds.clear();
  }

  void runStateServer()
  {
    auto next_tick = Clock::now();
    const bool periodic = options.state_period > std::chrono::milliseconds(0);

    while (!stop.load()) {
      std::vector<pollfd> fds;
      fds.push_back({wake_fd, POLLIN, 0});
      fds.push_back({state_listen_fd, POLLIN, 0});

      int wait_ms = 50;
      if (periodic) {
        const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
          next_tick - Clock::now()).count();
        wait_ms = left > 0 ? static_cast<int>(left) : 0;
      }

      const int r = ::poll(fds.data(), fds.size(), wait_ms);
      if (stop.load()) {
        break;
      }
      if (r > 0 && (fds[1].revents & POLLIN) != 0) {
        for (;;) {
          const int cfd = acceptClient(state_listen_fd);
          if (cfd < 0) {
            break;
          }
          std::lock_guard<std::mutex> lock(state_mu);
          pruneStateClientsLocked();
          if (active_state_fd < 0) {
            active_state_fd = cfd;
          } else {
            idle_state_fds.push_back(cfd);
          }
        }
      }

      if (periodic && Clock::now() >= next_tick) {
        pushStateFrame();
        next_tick = Clock::now() + options.state_period;
      }
    }
  }

  xmlrpc_c::rpcOutcome dispatchRpc(
    const std::string & method, const xmlrpc_c::paramList & params)
  {
    int forced_err = 0;
    bool has_forced_err = false;
    std::chrono::milliseconds delay{0};
    std::string model_copy;
    std::string web_copy;
    std::string ctrl_copy;
    double payload_copy = 0.0;
    std::array<double, 3> cog_copy{};
    std::array<double, 6> tcp_copy{};

    {
      std::lock_guard<std::mutex> lock(rpc_mu);
      ++call_counts[method];
      if (auto it = method_errors.find(method); it != method_errors.end()) {
        has_forced_err = true;
        forced_err = it->second;
      }
      if (auto it = method_delays.find(method); it != method_delays.end()) {
        delay = it->second;
      }
      model_copy = robot_model;
      web_copy = web_version;
      ctrl_copy = controller_version;
      payload_copy = payload_kg;
      cog_copy = payload_cog;
      tcp_copy = tcp_offset;
    }

    if (delay > std::chrono::milliseconds(0)) {
      if (!sleepCancellable(delay)) {
        return xmlrpc_c::rpcOutcome(xmlrpc_c::fault("shutting down"));
      }
    }

    if (method == "GetSoftwareVersion") {
      params.verifyEnd(0);
      if (has_forced_err) {
        xmlrpc_c::carray arr{xmlrpc_c::toValue(forced_err)};
        return xmlrpc_c::rpcOutcome(xmlrpc_c::value_array(arr));
      }
      xmlrpc_c::carray arr{
        xmlrpc_c::toValue(0),
        xmlrpc_c::toValue(model_copy),
        xmlrpc_c::toValue(web_copy),
        xmlrpc_c::toValue(ctrl_copy),
      };
      return xmlrpc_c::rpcOutcome(xmlrpc_c::value_array(arr));
    }

    if (method == "GetRobotRealtimeStateSamplePeriod") {
      params.verifyEnd(0);
      if (has_forced_err) {
        xmlrpc_c::carray arr{xmlrpc_c::toValue(forced_err)};
        return xmlrpc_c::rpcOutcome(xmlrpc_c::value_array(arr));
      }
      // the push period; manual push (0) reports the controller default, 8 ms
      const int period_ms = options.state_period.count() > 0 ?
        static_cast<int>(options.state_period.count()) : 8;
      xmlrpc_c::carray arr{xmlrpc_c::toValue(0), xmlrpc_c::toValue(period_ms)};
      return xmlrpc_c::rpcOutcome(xmlrpc_c::value_array(arr));
    }

    if (method == "GetTargetPayload") {
      (void)params.getInt(0);
      params.verifyEnd(1);
      if (has_forced_err) {
        xmlrpc_c::carray arr{xmlrpc_c::toValue(forced_err)};
        return xmlrpc_c::rpcOutcome(xmlrpc_c::value_array(arr));
      }
      xmlrpc_c::carray arr{xmlrpc_c::toValue(0), xmlrpc_c::toValue(payload_copy)};
      return xmlrpc_c::rpcOutcome(xmlrpc_c::value_array(arr));
    }

    if (method == "GetTargetPayloadCog") {
      (void)params.getInt(0);
      params.verifyEnd(1);
      if (has_forced_err) {
        xmlrpc_c::carray arr{xmlrpc_c::toValue(forced_err)};
        return xmlrpc_c::rpcOutcome(xmlrpc_c::value_array(arr));
      }
      xmlrpc_c::carray arr{
        xmlrpc_c::toValue(0),
        xmlrpc_c::toValue(cog_copy[0]),
        xmlrpc_c::toValue(cog_copy[1]),
        xmlrpc_c::toValue(cog_copy[2]),
      };
      return xmlrpc_c::rpcOutcome(xmlrpc_c::value_array(arr));
    }

    if (method == "GetTCPOffset") {
      (void)params.getInt(0);
      params.verifyEnd(1);
      if (has_forced_err) {
        xmlrpc_c::carray arr{xmlrpc_c::toValue(forced_err)};
        return xmlrpc_c::rpcOutcome(xmlrpc_c::value_array(arr));
      }
      xmlrpc_c::carray arr{xmlrpc_c::toValue(0)};
      for (double v : tcp_copy) {
        arr.push_back(xmlrpc_c::toValue(v));
      }
      return xmlrpc_c::rpcOutcome(xmlrpc_c::value_array(arr));
    }

    if (method == "ServoMoveStart" || method == "ServoMoveEnd" || method == "ResetAllError") {
      params.verifyEnd(0);
      return xmlrpc_c::rpcOutcome(xmlrpc_c::toValue(has_forced_err ? forced_err : 0));
    }

    if (method == "ServoJ") {
      const auto q_arr = params.getArray(0, 6, 6);
      const auto ext_arr = params.getArray(1, 4, 4);
      (void)ext_arr;
      (void)params.getDouble(2);
      (void)params.getDouble(3);
      const double cmd_t = params.getDouble(4);
      (void)params.getDouble(5);
      (void)params.getDouble(6);
      (void)params.getInt(7);
      params.verifyEnd(8);

      ServoJCall call;
      for (std::size_t i = 0; i < 6; ++i) {
        call.q_deg[i] = xmlrpc_c::value_double(q_arr[i]);
      }
      call.cmd_t_s = cmd_t;
      {
        std::lock_guard<std::mutex> lock(rpc_mu);
        servo_j_calls.push_back(call);
      }
      return xmlrpc_c::rpcOutcome(xmlrpc_c::toValue(has_forced_err ? forced_err : 0));
    }

    if (method == "ActGripper") {
      const int index = params.getInt(0);
      const int action = params.getInt(1);
      params.verifyEnd(2);
      {
        std::lock_guard<std::mutex> lock(rpc_mu);
        act_gripper_calls.push_back({index, action});
      }
      return xmlrpc_c::rpcOutcome(xmlrpc_c::toValue(has_forced_err ? forced_err : 0));
    }

    if (method == "MoveGripper") {
      const int index = params.getInt(0);
      const int pos = params.getInt(1);
      const int vel = params.getInt(2);
      const int force = params.getInt(3);
      const int max_time = params.getInt(4);
      const int block = params.getInt(5);
      (void)params.getInt(6);
      (void)params.getDouble(7);
      (void)params.getInt(8);
      (void)params.getInt(9);
      params.verifyEnd(10);
      {
        std::lock_guard<std::mutex> lock(rpc_mu);
        move_gripper_calls.push_back({index, pos, vel, force, max_time, block});
      }
      return xmlrpc_c::rpcOutcome(xmlrpc_c::toValue(has_forced_err ? forced_err : 0));
    }

    return xmlrpc_c::rpcOutcome(
      xmlrpc_c::fault("unknown method: " + method, xmlrpc_c::fault::CODE_NO_SUCH_METHOD));
  }

  void runRpcServer()
  {
    struct RpcClient
    {
      int fd = -1;
      std::string buf;
      int req_count = 0;
    };
    std::vector<RpcClient> clients;

    while (!stop.load()) {
      std::vector<pollfd> fds;
      fds.reserve(2 + clients.size());
      fds.push_back({wake_fd, POLLIN, 0});
      fds.push_back({rpc_listen_fd, POLLIN, 0});
      for (const auto & c : clients) {
        fds.push_back({c.fd, POLLIN, 0});
      }

      const int r = ::poll(fds.data(), fds.size(), 50);
      if (stop.load()) {
        break;
      }
      if (r <= 0) {
        continue;
      }

      if ((fds[1].revents & POLLIN) != 0) {
        for (;;) {
          const int cfd = acceptClient(rpc_listen_fd);
          if (cfd < 0) {
            break;
          }
          clients.push_back({cfd, {}, 0});
          std::lock_guard<std::mutex> lock(rpc_mu);
          ++rpc_connections;
        }
      }

      char tmp[4096];
      for (std::size_t idx = clients.size(); idx > 0; --idx) {
        const std::size_t ci = idx - 1;
        if ((fds[2 + ci].revents & (POLLIN | POLLERR | POLLHUP)) == 0) {
          continue;
        }
        bool drop_client = false;
        for (;;) {
          const ssize_t n = ::recv(clients[ci].fd, tmp, sizeof(tmp), 0);
          if (n > 0) {
            clients[ci].buf.append(tmp, static_cast<std::size_t>(n));
          } else if (n == 0) {
            drop_client = true;
            break;
          } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
            break;
          } else if (errno == EINTR) {
            continue;
          } else {
            drop_client = true;
            break;
          }
        }

        std::string body;
        while (!drop_client && parseHttpRequest(clients[ci].buf, body)) {
          std::string method_name;
          xmlrpc_c::paramList param_list;
          xmlrpc_c::rpcOutcome outcome;
          try {
            xmlrpc_c::xml::parseCall(body, &method_name, &param_list);
          } catch (const std::exception & e) {
            outcome = xmlrpc_c::rpcOutcome(
              xmlrpc_c::fault(e.what(), xmlrpc_c::fault::CODE_PARSE));
          }

          bool drop_without_reply = false;
          if (!method_name.empty()) {
            std::lock_guard<std::mutex> lock(rpc_mu);
            if (drop_next_rpc) {
              drop_next_rpc = false;
              drop_without_reply = true;
              ++call_counts[method_name];
            }
          }
          if (drop_without_reply) {
            drop_client = true;
            break;
          }

          if (!method_name.empty()) {
            try {
              outcome = dispatchRpc(method_name, param_list);
            } catch (const std::exception & e) {
              outcome = xmlrpc_c::rpcOutcome(
                xmlrpc_c::fault(e.what(), xmlrpc_c::fault::CODE_TYPE));
            }
          }

          std::string resp_xml;
          xmlrpc_c::xml::generateResponse(outcome, &resp_xml);
          ++clients[ci].req_count;

          bool close_conn = clients[ci].req_count >= 30;
          {
            std::lock_guard<std::mutex> lock(rpc_mu);
            if (force_next_close) {
              force_next_close = false;
              close_conn = true;
            }
          }
          const std::string http_resp = buildHttpResponse(resp_xml, close_conn);
          if (!sendAllFd(clients[ci].fd, http_resp.data(), http_resp.size()) || close_conn) {
            drop_client = true;
            break;
          }
        }

        if (drop_client) {
          ::close(clients[ci].fd);
          clients.erase(clients.begin() + static_cast<std::ptrdiff_t>(ci));
        }
      }
    }

    for (const auto & c : clients) {
      ::close(c.fd);
    }
  }

  void runInstantServer()
  {
    int active_fd = -1;
    std::vector<int> idle_fds;
    InstantFrameParser parser;

    auto promote_if_needed = [&]() {
        auto it = idle_fds.begin();
        while (it != idle_fds.end()) {
          if (isPeerDisconnected(*it)) {
            ::close(*it);
            it = idle_fds.erase(it);
          } else {
            ++it;
          }
        }
        if (active_fd < 0 && !idle_fds.empty()) {
          active_fd = idle_fds.front();
          idle_fds.erase(idle_fds.begin());
          parser.clear();
        }
      };

    while (!stop.load()) {
      std::vector<pollfd> fds;
      fds.push_back({wake_fd, POLLIN, 0});
      fds.push_back({instant_listen_fd, POLLIN, 0});
      if (active_fd >= 0) {
        fds.push_back({active_fd, POLLIN, 0});
      }

      const int r = ::poll(fds.data(), fds.size(), 50);
      if (stop.load()) {
        break;
      }
      if (r <= 0) {
        continue;
      }

      if ((fds[1].revents & POLLIN) != 0) {
        for (;;) {
          const int cfd = acceptClient(instant_listen_fd);
          if (cfd < 0) {
            break;
          }
          if (active_fd < 0) {
            active_fd = cfd;
            parser.clear();
          } else {
            idle_fds.push_back(cfd);
          }
        }
      }

      if (active_fd >= 0 && fds.size() > 2 &&
        (fds[2].revents & (POLLIN | POLLERR | POLLHUP)) != 0)
      {
        char buf[512];
        std::vector<InstantFrame> frames;
        bool drop_active = false;
        for (;;) {
          const ssize_t n = ::recv(active_fd, buf, sizeof(buf), 0);
          if (n > 0) {
            parser.feed(buf, static_cast<std::size_t>(n), frames);
          } else if (n == 0) {
            drop_active = true;
            break;
          } else if (errno == EAGAIN || errno == EWOULDBLOCK) {
            break;
          } else if (errno == EINTR) {
            continue;
          } else {
            drop_active = true;
            break;
          }
        }

        for (const auto & f : frames) {
          if (f.cnt == 44 && f.cmd_id == kStopCommandId && f.content == "STOP") {
            bool reply_enabled = true;
            std::chrono::milliseconds delay{0};
            {
              std::lock_guard<std::mutex> lock(instant_mu);
              ++stops;
              reply_enabled = instant_reply_enabled;
              delay = instant_reply_delay;
            }
            if (delay > std::chrono::milliseconds(0) && !sleepCancellable(delay)) {
              drop_active = true;
              break;
            }
            if (reply_enabled) {
              const std::string reply = encodeInstantFrame(44, kStopCommandId, "1");
              if (!sendAllFd(active_fd, reply.data(), reply.size())) {
                drop_active = true;
                break;
              }
            }
          }
        }

        if (drop_active) {
          ::close(active_fd);
          active_fd = -1;
          promote_if_needed();
        }
      }
    }

    if (active_fd >= 0) {
      ::close(active_fd);
    }
    for (int fd : idle_fds) {
      ::close(fd);
    }
  }
};

FakeController::FakeController()
: FakeController(Options{})
{
}

FakeController::FakeController(Options options)
: impl_(std::make_unique<Impl>(options))
{
}

FakeController::~FakeController() = default;

uint16_t FakeController::statePort() const { return impl_->state_port; }
uint16_t FakeController::rpcPort() const { return impl_->rpc_port; }
uint16_t FakeController::instantPort() const { return impl_->instant_port; }

void FakeController::setState(const RawStateFrame & state)
{
  std::lock_guard<std::mutex> lock(impl_->state_mu);
  impl_->raw_state = state;
}

void FakeController::modifyState(const std::function<void(RawStateFrame &)> & fn)
{
  std::lock_guard<std::mutex> lock(impl_->state_mu);
  fn(impl_->raw_state);
}

void FakeController::setStateFrameSize(std::size_t size)
{
  std::lock_guard<std::mutex> lock(impl_->state_mu);
  impl_->frame_size = size;
}

void FakeController::pushStateFrame()
{
  impl_->pushStateFrame();
}

void FakeController::pushRawStateBytes(const std::string & bytes)
{
  impl_->pushWireToActiveState(bytes);
}

void FakeController::disconnectStateClients()
{
  impl_->disconnectStateClients();
}

std::size_t FakeController::stateClientCount() const
{
  std::lock_guard<std::mutex> lock(impl_->state_mu);
  impl_->pruneStateClientsLocked();
  return (impl_->active_state_fd >= 0 ? 1 : 0) + impl_->idle_state_fds.size();
}

void FakeController::setVersionInfo(
  std::string robot_model, std::string web_version, std::string controller_version)
{
  std::lock_guard<std::mutex> lock(impl_->rpc_mu);
  impl_->robot_model = std::move(robot_model);
  impl_->web_version = std::move(web_version);
  impl_->controller_version = std::move(controller_version);
}

void FakeController::setPayloadInfo(
  double weight_kg, std::array<double, 3> cog_mm, std::array<double, 6> tcp_offset)
{
  std::lock_guard<std::mutex> lock(impl_->rpc_mu);
  impl_->payload_kg = weight_kg;
  impl_->payload_cog = cog_mm;
  impl_->tcp_offset = tcp_offset;
}

void FakeController::setMethodError(const std::string & method, int errcode)
{
  std::lock_guard<std::mutex> lock(impl_->rpc_mu);
  impl_->method_errors[method] = errcode;
}

void FakeController::clearMethodError(const std::string & method)
{
  std::lock_guard<std::mutex> lock(impl_->rpc_mu);
  impl_->method_errors.erase(method);
}

void FakeController::setMethodDelay(const std::string & method, std::chrono::milliseconds delay)
{
  std::lock_guard<std::mutex> lock(impl_->rpc_mu);
  impl_->method_delays[method] = delay;
}

void FakeController::forceNextConnectionClose()
{
  std::lock_guard<std::mutex> lock(impl_->rpc_mu);
  impl_->force_next_close = true;
}

void FakeController::dropNextRpcAfterRecv()
{
  std::lock_guard<std::mutex> lock(impl_->rpc_mu);
  impl_->drop_next_rpc = true;
}

std::size_t FakeController::rpcConnectionCount() const
{
  std::lock_guard<std::mutex> lock(impl_->rpc_mu);
  return impl_->rpc_connections;
}

std::size_t FakeController::callCount(const std::string & method) const
{
  std::lock_guard<std::mutex> lock(impl_->rpc_mu);
  const auto it = impl_->call_counts.find(method);
  return it == impl_->call_counts.end() ? 0 : it->second;
}

std::vector<FakeController::ServoJCall> FakeController::servoJCalls() const
{
  std::lock_guard<std::mutex> lock(impl_->rpc_mu);
  return impl_->servo_j_calls;
}

std::vector<FakeController::ActGripperCall> FakeController::actGripperCalls() const
{
  std::lock_guard<std::mutex> lock(impl_->rpc_mu);
  return impl_->act_gripper_calls;
}

std::vector<FakeController::MoveGripperCall> FakeController::moveGripperCalls() const
{
  std::lock_guard<std::mutex> lock(impl_->rpc_mu);
  return impl_->move_gripper_calls;
}

void FakeController::setInstantReplyEnabled(bool enabled)
{
  std::lock_guard<std::mutex> lock(impl_->instant_mu);
  impl_->instant_reply_enabled = enabled;
}

void FakeController::setInstantReplyDelay(std::chrono::milliseconds delay)
{
  std::lock_guard<std::mutex> lock(impl_->instant_mu);
  impl_->instant_reply_delay = delay;
}

std::size_t FakeController::stopCount() const
{
  std::lock_guard<std::mutex> lock(impl_->instant_mu);
  return impl_->stops;
}

}  // namespace fr_client_library
