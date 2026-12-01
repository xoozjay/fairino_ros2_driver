#include "fr_client_library/servo_sender.hpp"

#include <pthread.h>
#include <sched.h>

#include <cerrno>
#include <cmath>
#include <stdexcept>

namespace fr_client_library
{
namespace
{
bool finite(const JointArray & a)
{
  for (const double v : a) {
    if (!std::isfinite(v)) {
      return false;
    }
  }
  return true;
}
}  // namespace

ServoSender::ServoSender(std::string ip, uint16_t port, ServoSenderOptions options)
: options_(options), api_(std::move(ip), port, options.http)
{
  if (sem_init(&sem_, 0, 0) != 0) {
    throw std::runtime_error("sem_init failed");
  }
}

ServoSender::~ServoSender()
{
  stop();
  sem_destroy(&sem_);
}

ApiStatus ServoSender::start(const JointArray & initial_deg)
{
  if (options_.cmd_t_ms < 1 || options_.cmd_t_ms > 1000) {
    throw std::invalid_argument("cmdT must be a whole number of ms in [1, 1000]");
  }
  if (!finite(initial_deg)) {
    throw std::invalid_argument("initial joint position must be finite");
  }
  if (options_.rt_priority < 0 || options_.rt_priority > 99) {
    throw std::invalid_argument("rt_priority must be in [0, 99]");
  }
  if (options_.relief_cooldown_ms < 0) {
    throw std::invalid_argument("relief_cooldown_ms must be >= 0");
  }
  stop();

  if (!api_.connect()) {
    return ApiStatus{ApiError::Io, 0, "cannot connect"};
  }
  if (const ApiStatus st = api_.servoMoveStart(); !st.ok()) {
    api_.close();
    return st;
  }
  standing_ = initial_deg;
  Command drop;
  while (queue_.pop(drop)) {  // nothing is running: this thread is the consumer for now
  }
  while (sem_trywait(&sem_) == 0) {
  }
  comm_error_ = ApiError::None;
  halted_ = false;
  paused_ = false;
  have_last_sent_ = false;
  have_last_shorten_ = false;
  stop_ = false;
  running_ = true;
  thread_ = std::thread(&ServoSender::run, this);
  rt_granted_ = false;
  if (options_.rt_priority > 0) {
    sched_param param{};
    param.sched_priority = options_.rt_priority;
    rt_granted_ = pthread_setschedparam(thread_.native_handle(), SCHED_FIFO, &param) == 0;
  }
  return {};
}

ApiStatus ServoSender::stop()
{
  stop_ = true;
  wake();
  if (thread_.joinable()) {
    thread_.join();
  }
  running_ = false;
  if (!api_.connected()) {
    return ApiStatus{ApiError::NotConnected, 0, {}};
  }
  const ApiStatus st = api_.servoMoveEnd();
  api_.close();
  return st;
}

bool ServoSender::enqueue(const JointArray & joint_deg)
{
  if (!running_.load(std::memory_order_relaxed) || !finite(joint_deg)) {
    return false;
  }
  if (!queue_.push(Command{joint_deg})) {
    return false;
  }
  wake();
  return true;
}

void ServoSender::halt()
{
  halted_.store(true);
  wake();
}

void ServoSender::wake()
{
  sem_post(&sem_);
}

void ServoSender::waitForWork()
{
  while (sem_wait(&sem_) == -1 && errno == EINTR) {
  }
  while (sem_trywait(&sem_) == 0) {
  }
}

int ServoSender::segmentCmdTMs()
{
  if (options_.cmd_t_ms <= 1 || !options_.queue_depth) {
    return options_.cmd_t_ms;
  }
  const std::optional<int> depth = options_.queue_depth();
  if (depth && *depth > 0 && *depth <= 255) {
    const auto now = std::chrono::steady_clock::now();
    if (options_.relief_cooldown_ms > 0 && have_last_shorten_ &&
      now - last_shorten_ < std::chrono::milliseconds(options_.relief_cooldown_ms))
    {
      return options_.cmd_t_ms;
    }
    last_shorten_ = now;
    have_last_shorten_ = true;
    if (options_.on_shorten) {
      options_.on_shorten(*depth);
    }
    return options_.cmd_t_ms - 1;
  }
  return options_.cmd_t_ms;
}

bool ServoSender::send(const JointArray & q, int seg_cmd_t_ms)
{
  const ApiStatus st = api_.servoJ(q, seg_cmd_t_ms / 1000.0);
  if (st.ok()) {
    last_sent_ = q;
    have_last_sent_ = true;
  } else if (st.error == ApiError::Controller) {
    // The robot refused (e.g. a fault whose flag has not reached us yet): expected for the
    // frame in flight, not a communication failure. The caller decides from the state frame.
  } else {
    comm_error_ = st.error;  // the API closed the connection; not retried (it may have arrived)
    return false;
  }
  return true;
}

void ServoSender::run()
{
  try {
    stream();
  } catch (...) {
    comm_error_ = ApiError::Io;  // e.g. std::bad_alloc: handled like a broken connection
  }
  running_ = false;
}

void ServoSender::stream()
{
  Command cmd;
  while (!stop_ && comm_error_.load() == ApiError::None) {
    if (halted_) {
      while (queue_.pop(cmd)) {
      }
      paused_ = false;
      have_last_sent_ = false;
      have_last_shorten_ = false;
      waitForWork();
      continue;
    }

    if (!queue_.pop(cmd)) {
      waitForWork();
      continue;
    }

    if (paused_) {
      if (cmd.q == standing_) {
        continue;
      }
      paused_ = false;
    } else if (options_.at_rest && have_last_sent_ && cmd.q == last_sent_ &&
      options_.at_rest(cmd.q))
    {
      standing_ = cmd.q;   // the arm stands here: pause (sdk_quirks S18)
      paused_ = true;
      continue;
    }

    if (!send(cmd.q, segmentCmdTMs())) {
      break;
    }
  }
}

}  // namespace fr_client_library
