#include "fr_robot_driver/command_worker.hpp"

#include <pthread.h>
#include <sched.h>
#include <time.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>
#include <sstream>
#include <utility>

#include "fr_client_library/robot_model.hpp"
#include "fr_client_library/software_version.hpp"
#include "rclcpp/logging.hpp"

namespace fr_robot_driver
{
namespace
{
// Streaming -> Paused after this long without a new point: a dead band that does not depend on
// cmdT or on the state frame push period.
constexpr auto kIdlePause = std::chrono::milliseconds(100);

std::string formatArray(const double * data, std::size_t n)
{
  std::ostringstream oss;
  oss << "[";
  for (std::size_t i = 0; i < n; ++i) {
    if (i > 0) {
      oss << ", ";
    }
    oss << data[i];
  }
  oss << "]";
  return oss.str();
}
}  // namespace

CommandWorker::CommandWorker(
  Options options, rclcpp::Logger logger, StateReceiver & state_receiver,
  InstantWorker & instant_worker, GripperSlot & gripper_slot, const FkChecker & fk_checker)
: opts_(std::move(options)),
  logger_(logger),
  state_receiver_(state_receiver),
  instant_worker_(instant_worker),
  gripper_slot_(gripper_slot),
  fk_checker_(fk_checker),
  api_(opts_.ip, opts_.rpc_port)
{
  sem_init(&wake_sem_, 0, 0);
}

CommandWorker::~CommandWorker()
{
  requestStop();
  join();
  sem_destroy(&wake_sem_);
}

void CommandWorker::start()
{
  if (!thread_.joinable()) {
    stop_.store(false, std::memory_order_release);
    thread_ = std::thread(&CommandWorker::run, this);
  }
}

void CommandWorker::requestStop()
{
  stop_.store(true, std::memory_order_release);
  api_.close();
  wake();
}

void CommandWorker::join()
{
  if (thread_.joinable()) {
    thread_.join();
  }
}

void CommandWorker::wake()
{
  if (!wake_pending_.exchange(true, std::memory_order_acq_rel)) {
    sem_post(&wake_sem_);
  }
}

bool CommandWorker::pushPoint(const std::array<double, 6> & q_deg, bool changed)
{
  const bool ok = ring_.push(JointPoint{q_deg, changed});
  wake();
  return ok;
}

void CommandWorker::confirmGripperFromRt(uint64_t gen)
{
  gripper_confirm_ack_.store(gen, std::memory_order_release);
  wake();
}

void CommandWorker::abortGripperPendingFromRt()
{
  GripperGate expected = GripperGate::Pending;
  gripper_gate_.compare_exchange_strong(expected, GripperGate::Idle, std::memory_order_acq_rel);
  wake();
}

void CommandWorker::stopStreamNow()
{
  if (streaming_unstopped_.exchange(false, std::memory_order_acq_rel)) {
    immediate_stop_sent_.store(true, std::memory_order_release);
    instant_worker_.postStop();
  }
}

void CommandWorker::requestDeactivate()
{
  deactivate_requested_.store(true, std::memory_order_release);
  wake();
}

void CommandWorker::requestCleanup()
{
  cleanup_requested_.store(true, std::memory_order_release);
  wake();
}

void CommandWorker::notifyProtectiveStop()
{
  protective_stop_.store(true, std::memory_order_release);
  stopStreamNow();
  wake();
}

void CommandWorker::notifyFault()
{
  wake();
}

bool CommandWorker::isIdle() const
{
  const State s = state_.load(std::memory_order_acquire);
  return s == State::NoSession || s == State::Paused;
}

bool CommandWorker::waitForNoSession(std::chrono::milliseconds timeout)
{
  std::unique_lock<std::mutex> lock(state_mu_);
  return state_cv_.wait_for(lock, timeout, [&]() {
    const State s = state_.load(std::memory_order_acquire);
    return stop_.load(std::memory_order_acquire) || s == State::NoSession || s == State::Offline;
  }) && state_.load(std::memory_order_acquire) == State::NoSession;
}

bool CommandWorker::waitForOffline(std::chrono::milliseconds timeout)
{
  std::unique_lock<std::mutex> lock(state_mu_);
  return state_cv_.wait_for(lock, timeout, [&]() {
    return stop_.load(std::memory_order_acquire) ||
           state_.load(std::memory_order_acquire) == State::Offline;
  }) && state_.load(std::memory_order_acquire) == State::Offline;
}

void CommandWorker::setState(State s)
{
  {
    std::lock_guard<std::mutex> lock(state_mu_);
    state_.store(s, std::memory_order_release);
  }
  streaming_unstopped_.store(s == State::Streaming, std::memory_order_release);
  state_cv_.notify_all();
}

CommandWorker::RequestResult CommandWorker::submitRequest(
  ReqType type, std::chrono::milliseconds timeout)
{
  auto req = std::make_shared<Request>();
  req->type = type;
  req->deadline = std::chrono::steady_clock::now() + timeout;

  {
    std::lock_guard<std::mutex> lock(req_mu_);
    if (stop_.load(std::memory_order_acquire)) {
      return {false, 0, "worker stopping"};
    }
    req_queue_.push_back(req);
  }
  wake();

  std::unique_lock<std::mutex> lock(req_mu_);
  if (!req->cv.wait_until(lock, req->deadline, [&]() { return req->done || stop_.load(); })) {
    if (!req->started) {
      req->done = true;
      return {false, 0, "request timed out before starting"};
    }
    return {false, 0, "request timed out while executing"};
  }
  return req->result;
}

CommandWorker::RequestResult CommandWorker::configure(std::chrono::milliseconds timeout)
{
  return submitRequest(ReqType::Configure, timeout);
}

CommandWorker::RequestResult CommandWorker::resetAllError(std::chrono::milliseconds timeout)
{
  return submitRequest(ReqType::ResetAllError, timeout);
}

CommandWorker::RequestResult CommandWorker::servoMoveStart(std::chrono::milliseconds timeout)
{
  return submitRequest(ReqType::ServoMoveStart, timeout);
}

CommandWorker::RequestResult CommandWorker::activateGripper(std::chrono::milliseconds timeout)
{
  return submitRequest(ReqType::ActGripper, timeout);
}

bool CommandWorker::hasPendingActGripperRequest() const
{
  std::lock_guard<std::mutex> lock(req_mu_);
  const auto now = std::chrono::steady_clock::now();
  for (const auto & r : req_queue_) {
    if (!r->done && now < r->deadline && r->type == ReqType::ActGripper) {
      return true;
    }
  }
  return false;
}

std::shared_ptr<CommandWorker::Request> CommandWorker::popNextValidRequest()
{
  std::lock_guard<std::mutex> lock(req_mu_);
  const auto now = std::chrono::steady_clock::now();
  while (!req_queue_.empty()) {
    auto & front = req_queue_.front();
    if (front->done) {
      req_queue_.pop_front();
      continue;
    }
    if (now >= front->deadline) {
      front->done = true;
      front->result = {false, 0, "request deadline expired"};
      front->cv.notify_all();
      req_queue_.pop_front();
      continue;
    }
    auto req = front;
    req->started = true;
    req_queue_.pop_front();
    return req;
  }
  return nullptr;
}

std::shared_ptr<CommandWorker::Request> CommandWorker::popNextActGripperRequest()
{
  std::lock_guard<std::mutex> lock(req_mu_);
  const auto now = std::chrono::steady_clock::now();
  for (auto it = req_queue_.begin(); it != req_queue_.end(); ) {
    auto & r = *it;
    if (r->done) {
      it = req_queue_.erase(it);
      continue;
    }
    if (now >= r->deadline) {
      r->done = true;
      r->result = {false, 0, "request deadline expired"};
      r->cv.notify_all();
      it = req_queue_.erase(it);
      continue;
    }
    if (r->type == ReqType::ActGripper) {
      auto req = r;
      req->started = true;
      req_queue_.erase(it);
      return req;
    }
    ++it;
  }
  return nullptr;
}

void CommandWorker::completeRequest(const std::shared_ptr<Request> & req, RequestResult res)
{
  {
    std::lock_guard<std::mutex> lock(req_mu_);
    req->done = true;
    req->result = std::move(res);
  }
  req->cv.notify_all();
}

void CommandWorker::failPendingRequests(const std::string & reason, bool preserve_configure)
{
  std::deque<std::shared_ptr<Request>> to_fail;
  std::deque<std::shared_ptr<Request>> kept;
  {
    std::lock_guard<std::mutex> lock(req_mu_);
    while (!req_queue_.empty()) {
      auto req = req_queue_.front();
      req_queue_.pop_front();
      if (preserve_configure && req->type == ReqType::Configure && !req->done) {
        kept.push_back(std::move(req));
      } else if (!req->done) {
        req->done = true;
        req->result = {false, 0, reason};
        to_fail.push_back(std::move(req));
      }
    }
    req_queue_.swap(kept);
  }
  for (auto & req : to_fail) {
    req->cv.notify_all();
  }
}

void CommandWorker::waitUntilWakeOr(std::chrono::steady_clock::time_point deadline)
{
  if (deadline == std::chrono::steady_clock::time_point::max()) {
    while (!stop_.load(std::memory_order_acquire)) {
      if (sem_wait(&wake_sem_) == 0) {
        return;
      }
      if (errno != EINTR) {
        return;
      }
    }
    return;
  }

  const auto now = std::chrono::steady_clock::now();
  if (now >= deadline) {
    return;
  }
  const auto rem_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(deadline - now);
  struct timespec ts {};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  const int64_t total_ns = static_cast<int64_t>(ts.tv_nsec) + rem_ns.count();
  ts.tv_sec += total_ns / 1000000000LL;
  ts.tv_nsec = total_ns % 1000000000LL;

  while (!stop_.load(std::memory_order_acquire)) {
    if (sem_clockwait(&wake_sem_, CLOCK_MONOTONIC, &ts) == 0) {
      return;
    }
    if (errno == ETIMEDOUT) {
      return;
    }
    if (errno != EINTR) {
      return;
    }
  }
}

bool CommandWorker::hasImmediateWork(const StateSnapshot & snap) const
{
  if (stop_.load(std::memory_order_acquire)) {
    return true;
  }
  const State s = state_.load(std::memory_order_acquire);
  if (s == State::Stopping) {
    return true;
  }
  if (cleanup_requested_.load(std::memory_order_acquire) &&
      (s == State::NoSession || s == State::Paused ||
       s == State::Streaming || s == State::GripperPending))
  {
    return true;
  }
  if (deactivate_requested_.load(std::memory_order_acquire) &&
      (s == State::Paused || s == State::Streaming || s == State::GripperPending))
  {
    return true;
  }
  if (!ring_.empty()) {
    return true;
  }
  if (s == State::Paused && snap.raw.mc_queue_len == 0 && gripper_slot_.hasPending()) {
    return true;
  }
  if (s == State::GripperPending &&
      (gripper_gate_.load(std::memory_order_acquire) == GripperGate::Idle ||
       gripper_confirm_ack_.load(std::memory_order_acquire) ==
       gripper_pending_gen_.load(std::memory_order_acquire)))
  {
    return true;
  }
  {
    std::lock_guard<std::mutex> lock(req_mu_);
    if (!req_queue_.empty() && (s == State::Offline || s == State::NoSession)) {
      return true;
    }
  }
  return false;
}

void CommandWorker::transitionToOffline(bool preserve_configure)
{
  api_.close();
  instant_worker_.disconnect();
  ring_.clear();
  gripper_gate_.store(GripperGate::Idle, std::memory_order_release);
  deactivate_requested_.store(false, std::memory_order_release);
  cleanup_requested_.store(false, std::memory_order_release);
  protective_stop_.store(false, std::memory_order_release);
  stop_need_instant_stop_ = false;
  immediate_stop_sent_.store(false, std::memory_order_release);
  has_shortened_ = false;
  last_logged_err_.clear();

  const StateSnapshot snap = state_receiver_.readCmd();
  gripper_slot_.abortAllImmediately(snap.gripper_opening_m);
  failPendingRequests("link lost / offline", preserve_configure);
  setState(State::Offline);
}

bool CommandWorker::checkLinkLoss(const StateSnapshot & snap)
{
  const State s = state_.load(std::memory_order_acquire);
  if (s == State::Offline) {
    return false;
  }
  const uint64_t expected_losses = configured_link_loss_count_.load(std::memory_order_acquire);
  if (!snap.link_up || snap.link_loss_count != expected_losses) {
    RCLCPP_ERROR(logger_, "State stream link lost; transitioning CommandWorker to Offline");
    if (s != State::NoSession) {
      session_fault_stop_.store(true, std::memory_order_release);
    }
    transitionToOffline(false);
    return true;
  }
  return false;
}

void CommandWorker::enterStopping(bool from_streaming, bool controller_fault)
{
  stop_need_instant_stop_ = from_streaming && !controller_fault;
  setState(State::Stopping);
}

void CommandWorker::logControllerError(const std::string & method, int code)
{
  auto it = last_logged_err_.find(method);
  if (it != last_logged_err_.end() && it->second == code) {
    return;
  }
  last_logged_err_[method] = code;
  RCLCPP_ERROR(logger_, "%s returned controller error code %d", method.c_str(), code);
}

void CommandWorker::clearControllerError(const std::string & method)
{
  last_logged_err_.erase(method);
}

void CommandWorker::sendServoJ(const std::array<double, 6> & q_deg, const StateSnapshot & snap)
{
  int cmd_t = opts_.cmd_t_ms;
  const auto now = std::chrono::steady_clock::now();
  if (snap.link_up && snap.raw.mc_queue_len > 0 && cmd_t > 1) {
    if (!has_shortened_ ||
        (now - last_shorten_time_) >= std::chrono::milliseconds(opts_.cmd_t_cooldown_ms))
    {
      cmd_t = std::max(1, cmd_t - 1);
      has_shortened_ = true;
      last_shorten_time_ = now;
    }
  }

  const auto st =
    api_.servoJ(q_deg, cmd_t, std::chrono::milliseconds(opts_.servoj_timeout_ms));
  if (st.ok()) {
    clearControllerError("ServoJ");
  } else if (st.outcome == fr_client_library::ApiOutcome::ControllerError) {
    logControllerError("ServoJ", st.code);
  }
}

void CommandWorker::handleConfigure(const std::shared_ptr<Request> & req)
{
  cleanup_requested_.store(false, std::memory_order_release);
  session_fault_stop_.store(false, std::memory_order_release);

  const auto rpc_timeout = std::chrono::milliseconds(opts_.rpc_timeout_ms);
  auto fail = [&](const std::string & msg) {
    api_.close();
    instant_worker_.disconnect();
    completeRequest(req, {false, 0, msg});
  };

  if (!api_.connect(rpc_timeout)) {
    fail("failed to connect TCP 20003");
    return;
  }

  const auto ver_res = api_.getSoftwareVersion(rpc_timeout);
  if (!ver_res.ok()) {
    fail("GetSoftwareVersion failed: " + ver_res.status.message);
    return;
  }

  const auto & ver = ver_res.value;
  if (!ver.parsed_version.has_value()) {
    if (!opts_.allow_unverified_version) {
      fail("unparseable software version '" + ver.web_version + "'");
      return;
    }
    RCLCPP_WARN(
      logger_, "Unparseable controller software version '%s' allowed by parameter",
      ver.web_version.c_str());
  } else if (!fr_client_library::isVerifiedVersion(*ver.parsed_version)) {
    if (!opts_.allow_unverified_version) {
      fail("unverified controller software version '" + ver.web_version + "'");
      return;
    }
    RCLCPP_WARN(
      logger_, "Unverified controller software version '%s' allowed by parameter",
      ver.web_version.c_str());
  }

  const char * mapped_model = fr_client_library::descriptionModelFor(ver.robot_model);
  if (mapped_model == nullptr) {
    if (!opts_.allow_unknown_model) {
      fail("unknown controller robot_model '" + ver.robot_model + "'");
      return;
    }
    RCLCPP_WARN(
      logger_, "Unknown controller robot_model '%s' allowed by parameter",
      ver.robot_model.c_str());
  } else if (!opts_.expected_model.empty() && opts_.expected_model != mapped_model) {
    fail(
      "controller model '" + ver.robot_model + "' maps to '" + mapped_model +
      "', expected '" + opts_.expected_model + "'");
    return;
  }

  const auto period_res = api_.getRealtimeStateSamplePeriod(rpc_timeout);
  if (!period_res.ok()) {
    fail("GetRobotRealtimeStateSamplePeriod failed: " + period_res.status.message);
    return;
  }
  const auto link_timeout =
    std::max(std::chrono::milliseconds(3 * period_res.value), std::chrono::milliseconds(100));
  state_receiver_.setLinkTimeout(link_timeout);
  RCLCPP_INFO(
    logger_, "State frame push period %d ms; link-loss timeout %lld ms", period_res.value,
    static_cast<long long>(link_timeout.count()));

  // Wait for a fresh state frame using readCmd() + semaphore wakeup.
  const auto frame_deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(opts_.configure_first_frame_ms);
  StateSnapshot snap;
  while (!stop_.load(std::memory_order_acquire)) {
    wake_pending_.store(false, std::memory_order_release);
    snap = state_receiver_.readCmd();
    if (snap.link_up) {
      break;
    }
    if (std::chrono::steady_clock::now() >= frame_deadline) {
      break;
    }
    waitUntilWakeOr(frame_deadline);
  }
  if (!snap.link_up) {
    fail("timed out waiting for fresh state frame on TCP 20004");
    return;
  }

  if (opts_.fk_check) {
    const auto fk = fk_checker_.check(
      snap.raw.q_deg, snap.raw.flange_pose, opts_.fk_pos_tol_mm, opts_.fk_ang_tol_deg);
    if (!fk.ok) {
      fail("FK cross-check failed: " + fk.detail);
      return;
    }
    RCLCPP_INFO(logger_, "FK cross-check passed (%s)", fk.detail.c_str());
  }

  const auto payload_res = api_.getTargetPayload(rpc_timeout);
  const auto cog_res = api_.getTargetPayloadCog(rpc_timeout);
  const auto tcp_res = api_.getTcpOffset(rpc_timeout);
  if (!payload_res.ok() || !cog_res.ok() || !tcp_res.ok()) {
    fail("failed to query payload/cog/tcp during configure");
    return;
  }
  RCLCPP_INFO(
    logger_,
    "Controller configured: model=%s web=%s ctrl=%s tool=%d payload=%f kg cog=%s mm tcp=%s",
    ver.robot_model.c_str(), ver.web_version.c_str(), ver.controller_version.c_str(),
    snap.raw.tool,
    payload_res.value,
    formatArray(cog_res.value.data(), 3).c_str(),
    formatArray(tcp_res.value.data(), 6).c_str());

  if (!instant_worker_.connect()) {
    fail("failed to connect TCP 8080");
    return;
  }

  const StateSnapshot latest = state_receiver_.readCmd();
  if (!latest.link_up) {
    fail("state stream dropped during configure");
    return;
  }

  configured_link_loss_count_.store(latest.link_loss_count, std::memory_order_release);
  deactivate_requested_.store(false, std::memory_order_release);
  cleanup_requested_.store(false, std::memory_order_release);
  protective_stop_.store(false, std::memory_order_release);
  session_fault_stop_.store(false, std::memory_order_release);
  has_shortened_ = false;
  last_logged_err_.clear();
  ring_.clear();
  setState(State::NoSession);
  completeRequest(req, {true, 0, "configured"});
}

void CommandWorker::handleActGripper(const std::shared_ptr<Request> & req, State return_state)
{
  setState(State::Gripper);
  gripper_gate_.store(GripperGate::Confirmed, std::memory_order_release);

  {
    const StateSnapshot s = state_receiver_.readCmd();
    gripper_slot_.abortPendingAndFlagInflight(s.gripper_opening_m);
  }

  const auto st =
    api_.actGripper(opts_.gripper_index, std::chrono::milliseconds(opts_.rpc_timeout_ms));
  if (st.outcome == fr_client_library::ApiOutcome::ControllerError) {
    logControllerError("ActGripper", st.code);
    gripper_command_failures_.fetch_add(1, std::memory_order_acq_rel);
    completeRequest(req, {false, st.code, "ActGripper controller error"});
    gripper_gate_.store(GripperGate::Idle, std::memory_order_release);
    setState(return_state);
    return;
  }
  RequestResult res{false, 0, "timed out waiting for gripper activation"};
  if (st.ok()) {
    clearControllerError("ActGripper");
  } else {
    // The controller may still execute it and open the gripper: hold the arm and let the state
    // frames decide, as for MoveGripper.
    res.detail += " (ActGripper no response: " + st.message + ")";
  }

  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::milliseconds(opts_.act_gripper_timeout_ms);
  bool fault_seen = false;

  while (!stop_.load(std::memory_order_acquire)) {
    wake_pending_.store(false, std::memory_order_release);
    const StateSnapshot snap = state_receiver_.readCmd();
    if (checkLinkLoss(snap)) {
      completeRequest(req, {false, 0, "link lost during ActGripper"});
      return;
    }

    JointPoint discarded;
    while (ring_.pop(discarded)) {}

    if (protective_stop_.load(std::memory_order_acquire) || classifyRobotFault(snap.raw) != 0) {
      fault_seen = true;
    }

    if (isGripperActive(snap.raw, opts_.gripper_index) && snap.raw.gripper_fault == 0) {
      res = {true, 0, "gripper activated"};
      break;
    }

    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      break;
    }
    waitUntilWakeOr(deadline);
  }

  completeRequest(req, std::move(res));
  gripper_gate_.store(GripperGate::Idle, std::memory_order_release);

  const bool user_stop =
    deactivate_requested_.load(std::memory_order_acquire) ||
    cleanup_requested_.load(std::memory_order_acquire);
  if (return_state == State::Paused && fault_seen && !user_stop) {
    session_fault_stop_.store(true, std::memory_order_release);
    enterStopping(false, true);
    return;
  }
  setState(return_state);
}

void CommandWorker::handleMoveGripper(State return_state)
{
  auto cmd = gripper_slot_.takePendingToInflight();
  if (!cmd) {
    gripper_gate_.store(GripperGate::Idle, std::memory_order_release);
    setState(return_state);
    return;
  }

  setState(State::Gripper);

  const uint64_t zero_seq_before = state_receiver_.gripperZeroSeq();
  state_receiver_.setMoveHint(cmd->pos_pct);

  const auto start_time = std::chrono::steady_clock::now();
  const auto deadline = start_time + std::chrono::milliseconds(opts_.move_gripper_timeout_ms);

  const auto st = api_.moveGripper(
    opts_.gripper_index, cmd->pos_pct, 50, cmd->force_pct, opts_.move_gripper_timeout_ms,
    std::chrono::milliseconds(opts_.rpc_timeout_ms));

  if (st.outcome == fr_client_library::ApiOutcome::ControllerError) {
    logControllerError("MoveGripper", st.code);
    gripper_command_failures_.fetch_add(1, std::memory_order_acq_rel);
    const StateSnapshot snap = state_receiver_.readCmd();
    gripper_slot_.finishInflight(
      cmd->id, GripperSlot::GoalTerminalStatus::Aborted, false, false, snap.gripper_opening_m);
    state_receiver_.setMoveHint(-1);
    gripper_gate_.store(GripperGate::Idle, std::memory_order_release);
    setState(return_state);
    return;
  }
  if (st.ok()) {
    clearControllerError("MoveGripper");
  }

  bool seen_zero_done = false;
  bool has_candidate = false;
  uint8_t cand_done = 0;
  uint8_t cand_pos = 0;
  std::chrono::steady_clock::time_point cand_since{};
  bool finished = false;
  bool fault_seen = false;

  while (!stop_.load(std::memory_order_acquire)) {
    wake_pending_.store(false, std::memory_order_release);
    const StateSnapshot snap = state_receiver_.readCmd();
    if (checkLinkLoss(snap)) {
      state_receiver_.setMoveHint(-1);
      return;
    }

    JointPoint discarded;
    while (ring_.pop(discarded)) {}

    const bool robot_fault =
      protective_stop_.load(std::memory_order_acquire) || classifyRobotFault(snap.raw) != 0;
    if (robot_fault) {
      fault_seen = true;
    }
    if (deactivate_requested_.load(std::memory_order_acquire) ||
        cleanup_requested_.load(std::memory_order_acquire) ||
        robot_fault ||
        !isGripperActive(snap.raw, opts_.gripper_index) ||
        snap.raw.gripper_fault != 0)
    {
      gripper_slot_.abortPendingAndFlagInflight(snap.gripper_opening_m);
    }

    if (st.ok()) {
      if (state_receiver_.gripperZeroSeq() > zero_seq_before || snap.raw.gripper_motion_done == 0) {
        seen_zero_done = true;
      }
      if (snap.raw.gripper_motion_done == 0) {
        has_candidate = false;
      } else if (seen_zero_done) {
        const bool pos_ok = (cmd->pos_pct == 0) || (snap.raw.gripper_position != 0);
        if (!pos_ok) {
          has_candidate = false;
        } else {
          const auto now = std::chrono::steady_clock::now();
          if (!has_candidate ||
              snap.raw.gripper_motion_done != cand_done ||
              snap.raw.gripper_position != cand_pos)
          {
            has_candidate = true;
            cand_done = snap.raw.gripper_motion_done;
            cand_pos = snap.raw.gripper_position;
            cand_since = now;
          } else if ((now - cand_since) >= std::chrono::milliseconds(opts_.gripper_stable_ms)) {
            if (cand_done == 1) {
              gripper_slot_.finishInflight(
                cmd->id, GripperSlot::GoalTerminalStatus::Succeeded, true, false,
                snap.gripper_opening_m);
            } else if (cand_done == 2) {
              gripper_slot_.finishInflight(
                cmd->id, GripperSlot::GoalTerminalStatus::Succeeded, false, true,
                snap.gripper_opening_m);
            } else {
              gripper_command_failures_.fetch_add(1, std::memory_order_acq_rel);
              gripper_slot_.finishInflight(
                cmd->id, GripperSlot::GoalTerminalStatus::Aborted, false, false,
                snap.gripper_opening_m);
            }
            finished = true;
            break;
          }
        }
      }
    }

    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      break;
    }
    auto wake_at = deadline;
    if (has_candidate) {
      wake_at = std::min(deadline, cand_since + std::chrono::milliseconds(opts_.gripper_stable_ms));
    }
    waitUntilWakeOr(wake_at);
  }

  if (!finished && !stop_.load(std::memory_order_acquire)) {
    const StateSnapshot snap = state_receiver_.readCmd();
    gripper_command_failures_.fetch_add(1, std::memory_order_acq_rel);
    gripper_slot_.finishInflight(
      cmd->id, GripperSlot::GoalTerminalStatus::Aborted, false, false, snap.gripper_opening_m);
  }

  state_receiver_.setMoveHint(-1);
  gripper_gate_.store(GripperGate::Idle, std::memory_order_release);

  const bool user_stop =
    deactivate_requested_.load(std::memory_order_acquire) ||
    cleanup_requested_.load(std::memory_order_acquire);
  if (return_state == State::Paused && fault_seen && !user_stop) {
    session_fault_stop_.store(true, std::memory_order_release);
    enterStopping(false, true);
    return;
  }
  setState(return_state);
}

void CommandWorker::handleStopping()
{
  const bool immediate_stop_sent = immediate_stop_sent_.exchange(false, std::memory_order_acq_rel);
  const bool need_instant_stop = stop_need_instant_stop_ || immediate_stop_sent;
  stop_need_instant_stop_ = false;

  // Must clear point ring and unstarted requests BEFORE issuing STOP so queued
  // points cannot restart the arm after deceleration.
  ring_.clear();
  {
    const StateSnapshot snap = state_receiver_.readCmd();
    gripper_slot_.abortPendingAndFlagInflight(snap.gripper_opening_m);
  }
  failPendingRequests("hardware stopping");

  const StateSnapshot snap = state_receiver_.readCmd();
  if (checkLinkLoss(snap)) {
    return;
  }

  if (need_instant_stop) {
    const auto stop_st = instant_worker_.sendStop();
    if (stop_st == fr_client_library::InstantStatus::Timeout) {
      RCLCPP_WARN(logger_, "8080 STOP timed out");
    } else if (stop_st == fr_client_library::InstantStatus::Disconnected) {
      RCLCPP_WARN(logger_, "8080 STOP failed: channel disconnected");
    }
  }

  const StateSnapshot post_stop_snap = state_receiver_.readCmd();
  if (checkLinkLoss(post_stop_snap)) {
    return;
  }

  const auto end_st = api_.servoMoveEnd(std::chrono::milliseconds(opts_.rpc_timeout_ms));
  if (end_st.outcome == fr_client_library::ApiOutcome::ControllerError) {
    logControllerError("ServoMoveEnd", end_st.code);
  } else if (end_st.ok()) {
    clearControllerError("ServoMoveEnd");
  }

  deactivate_requested_.store(false, std::memory_order_release);
  has_shortened_ = false;
  setState(State::NoSession);
}

void CommandWorker::run()
{
  if (opts_.rt_priority > 0) {
    struct sched_param sp {};
    sp.sched_priority = opts_.rt_priority;
    const int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
    if (rc != 0) {
      RCLCPP_WARN(
        logger_, "Failed to set SCHED_FIFO priority %d on CommandWorker: %s",
        opts_.rt_priority, std::strerror(rc));
    }
  }

  while (!stop_.load(std::memory_order_acquire)) {
    wake_pending_.store(false, std::memory_order_release);

    const StateSnapshot snap = state_receiver_.readCmd();
    if (checkLinkLoss(snap)) {
      continue;
    }

    const State cur = state_.load(std::memory_order_acquire);
    switch (cur) {
      case State::Offline: {
        cleanup_requested_.store(false, std::memory_order_release);
        JointPoint discarded;
        while (ring_.pop(discarded)) {}
        auto req = popNextValidRequest();
        if (req) {
          if (req->type == ReqType::Configure) {
            handleConfigure(req);
          } else {
            completeRequest(req, {false, 0, "hardware offline (not configured)"});
          }
          continue;
        }
        break;
      }

      case State::NoSession: {
        if (cleanup_requested_.load(std::memory_order_acquire)) {
          transitionToOffline(true);
          continue;
        }
        deactivate_requested_.store(false, std::memory_order_release);

        JointPoint discarded;
        while (ring_.pop(discarded)) {}

        auto req = popNextValidRequest();
        if (req) {
          const auto rpc_timeout = std::chrono::milliseconds(opts_.rpc_timeout_ms);
          switch (req->type) {
            case ReqType::Configure:
              completeRequest(req, {false, 0, "already configured"});
              break;
            case ReqType::ResetAllError: {
              const auto st = api_.resetAllError(rpc_timeout);
              if (st.ok()) {
                clearControllerError("ResetAllError");
                completeRequest(req, {true, 0, "ok"});
              } else if (st.outcome == fr_client_library::ApiOutcome::ControllerError) {
                logControllerError("ResetAllError", st.code);
                completeRequest(req, {false, st.code, "ResetAllError controller error"});
              } else {
                completeRequest(req, {false, 0, "ResetAllError no response: " + st.message});
              }
              break;
            }
            case ReqType::ServoMoveStart: {
              const auto st = api_.servoMoveStart(rpc_timeout);
              if (st.ok()) {
                clearControllerError("ServoMoveStart");
                // Do not clear deactivate_requested_: if on_activate timed out and requested
                // deactivation, the next loop iteration in Paused immediately enters Stopping.
                protective_stop_.store(false, std::memory_order_release);
                session_fault_stop_.store(false, std::memory_order_release);
                has_shortened_ = false;
                setState(State::Paused);
                completeRequest(req, {true, 0, "ok"});
              } else if (st.outcome == fr_client_library::ApiOutcome::ControllerError) {
                logControllerError("ServoMoveStart", st.code);
                completeRequest(req, {false, st.code, "ServoMoveStart controller error"});
              } else {
                completeRequest(req, {false, 0, "ServoMoveStart no response: " + st.message});
              }
              break;
            }
            case ReqType::ActGripper:
              handleActGripper(req, State::NoSession);
              break;
          }
          continue;
        }
        break;
      }

      case State::Paused: {
        const bool user_stop =
          deactivate_requested_.load(std::memory_order_acquire) ||
          cleanup_requested_.load(std::memory_order_acquire);
        const bool fault =
          protective_stop_.load(std::memory_order_acquire) || classifyRobotFault(snap.raw) != 0;
        if (user_stop || fault) {
          if (fault && !user_stop) {
            session_fault_stop_.store(true, std::memory_order_release);
          }
          enterStopping(false, classifyRobotFault(snap.raw) != 0);
          continue;
        }

        JointPoint pt;
        const bool popped = ring_.pop(pt);
        if (popped && pt.changed) {
          last_new_point_time_ = std::chrono::steady_clock::now();
          setState(State::Streaming);
          sendServoJ(pt.q_deg, snap);
          continue;
        }

        if ((hasPendingActGripperRequest() || gripper_slot_.hasPending()) &&
            snap.raw.mc_queue_len == 0)
        {
          gripper_pending_gen_.fetch_add(1, std::memory_order_acq_rel);
          gripper_gate_.store(GripperGate::Pending, std::memory_order_release);
          setState(State::GripperPending);
          continue;
        }

        if (popped && !opts_.pause_when_idle) {
          sendServoJ(pt.q_deg, snap);
          continue;
        }

        if (snap.raw.mc_queue_len == 0) {
          auto req = popNextValidRequest();
          if (req) {
            completeRequest(req, {false, 0, "request not allowed in Paused"});
            continue;
          }
        }
        break;
      }

      case State::Streaming: {
        const bool user_stop =
          deactivate_requested_.load(std::memory_order_acquire) ||
          cleanup_requested_.load(std::memory_order_acquire);
        const bool fault =
          protective_stop_.load(std::memory_order_acquire) || classifyRobotFault(snap.raw) != 0;
        if (user_stop || fault) {
          if (fault && !user_stop) {
            session_fault_stop_.store(true, std::memory_order_release);
          }
          enterStopping(true, classifyRobotFault(snap.raw) != 0);
          continue;
        }

        JointPoint pt;
        if (ring_.pop(pt)) {
          if (pt.changed) {
            last_new_point_time_ = std::chrono::steady_clock::now();
          }
          sendServoJ(pt.q_deg, snap);
          continue;
        }

        if (std::chrono::steady_clock::now() - last_new_point_time_ >= kIdlePause) {
          setState(State::Paused);
          continue;
        }
        break;
      }

      case State::GripperPending: {
        const bool user_stop =
          deactivate_requested_.load(std::memory_order_acquire) ||
          cleanup_requested_.load(std::memory_order_acquire);
        const bool fault =
          protective_stop_.load(std::memory_order_acquire) || classifyRobotFault(snap.raw) != 0;
        if (user_stop || fault) {
          gripper_gate_.store(GripperGate::Idle, std::memory_order_release);
          if (fault && !user_stop) {
            session_fault_stop_.store(true, std::memory_order_release);
          }
          enterStopping(false, classifyRobotFault(snap.raw) != 0);
          continue;
        }

        if (!ring_.empty() ||
            gripper_gate_.load(std::memory_order_acquire) == GripperGate::Idle ||
            (!gripper_slot_.hasPending() && !hasPendingActGripperRequest()))
        {
          gripper_gate_.store(GripperGate::Idle, std::memory_order_release);
          setState(State::Paused);
          continue;
        }

        const uint64_t pending_gen = gripper_pending_gen_.load(std::memory_order_acquire);
        if (gripper_confirm_ack_.load(std::memory_order_acquire) == pending_gen) {
          GripperGate expected = GripperGate::Pending;
          if (gripper_gate_.compare_exchange_strong(
                expected, GripperGate::Confirmed, std::memory_order_acq_rel))
          {
            auto req = popNextActGripperRequest();
            if (req) {
              handleActGripper(req, State::Paused);
            } else {
              handleMoveGripper(State::Paused);
            }
            continue;
          }
          setState(State::Paused);
          continue;
        }
        break;
      }

      case State::Gripper:
        break;

      case State::Stopping:
        handleStopping();
        continue;
    }

    if (!hasImmediateWork(state_receiver_.readCmd())) {
      waitUntilWakeOr(
        state_.load(std::memory_order_acquire) == State::Streaming ?
        last_new_point_time_ + kIdlePause : std::chrono::steady_clock::time_point::max());
    }
  }

  api_.close();
  instant_worker_.disconnect();
  failPendingRequests("worker stopped");
}

}  // namespace fr_robot_driver
