// Dedicated TCP 20003 command-state-machine thread (ServoJ, gripper, RPC requests).
#pragma once

#include <semaphore.h>

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>

#include "fr_client_library/robot_api.hpp"
#include "fr_robot_driver/fk_checker.hpp"
#include "fr_robot_driver/gripper_slot.hpp"
#include "fr_robot_driver/instant_worker.hpp"
#include "fr_robot_driver/spsc_ring.hpp"
#include "fr_robot_driver/state_receiver.hpp"
#include "rclcpp/logger.hpp"

namespace fr_robot_driver
{
class CommandWorker
{
public:
  enum class State : uint8_t
  {
    Offline = 0,
    NoSession,
    Paused,
    Streaming,
    GripperPending,
    Gripper,
    Stopping,
  };

  enum class GripperGate : uint8_t
  {
    Idle = 0,
    Pending = 1,
    Confirmed = 2,
  };

  struct JointPoint
  {
    std::array<double, 6> q_deg{};
    bool changed = false;
  };

  struct Options
  {
    std::string ip;
    uint16_t rpc_port = 20003;
    int cmd_t_ms = 8;
    int rt_priority = 0;
    bool pause_when_idle = true;

    bool allow_unverified_version = false;
    std::string expected_model;
    bool allow_unknown_model = false;

    bool fk_check = true;
    double fk_pos_tol_mm = 10.0;
    double fk_ang_tol_deg = 1.0;

    int gripper_index = 1;

    int configure_first_frame_ms = 2000;
    int servoj_timeout_ms = 100;
    int rpc_timeout_ms = 1000;
    int cmd_t_cooldown_ms = 200;
    int move_gripper_timeout_ms = 30000;
    int gripper_stable_ms = 300;
    int act_gripper_timeout_ms = 3000;
  };

  struct RequestResult
  {
    bool ok = false;
    int controller_code = 0;
    std::string detail;
  };

  CommandWorker(
    Options options, rclcpp::Logger logger, StateReceiver & state_receiver,
    InstantWorker & instant_worker, GripperSlot & gripper_slot, const FkChecker & fk_checker);
  ~CommandWorker();

  CommandWorker(const CommandWorker &) = delete;
  CommandWorker & operator=(const CommandWorker &) = delete;

  void start();
  void requestStop();
  void join();

  // RT-safe wakeup (wait-free).
  void wake();

  // RT-safe joint point push. Returns false if the 256-entry ring is full.
  bool pushPoint(const std::array<double, 6> & q_deg, bool changed);

  // RT-safe GripperGate accessors for read() / write().
  GripperGate gripperGate() const
  {
    return gripper_gate_.load(std::memory_order_acquire);
  }
  bool isGripperBusy() const
  {
    return gripper_gate_.load(std::memory_order_acquire) != GripperGate::Idle;
  }
  uint64_t gripperPendingGen() const
  {
    return gripper_pending_gen_.load(std::memory_order_acquire);
  }
  void confirmGripperFromRt(uint64_t gen);
  void abortGripperPendingFromRt();

  // Executor-thread synchronous requests (bounded by deadline).
  RequestResult configure(std::chrono::milliseconds timeout);
  RequestResult resetAllError(std::chrono::milliseconds timeout);
  RequestResult servoMoveStart(std::chrono::milliseconds timeout);
  RequestResult activateGripper(std::chrono::milliseconds timeout);

  // RT-safe: sends STOP on TCP 8080 at once if ServoJ is streaming, without waiting for the ServoJ
  // in flight. That ServoJ can still reach the controller after the STOP, so Stopping sends a second
  // STOP once it has returned. Request the stop first, so that no further point follows.
  void stopStreamNow();

  // RT-safe / async signals.
  void requestDeactivate();
  void requestCleanup();
  void notifyProtectiveStop();
  void notifyFault();

  bool sessionFaultStopped() const
  {
    return session_fault_stop_.load(std::memory_order_acquire);
  }
  void clearSessionFaultStop()
  {
    session_fault_stop_.store(false, std::memory_order_release);
  }

  bool waitForNoSession(std::chrono::milliseconds timeout);
  bool waitForOffline(std::chrono::milliseconds timeout);

  // Accessors for ~/status.
  State state() const { return state_.load(std::memory_order_acquire); }
  bool isIdle() const;
  uint64_t configuredLinkLossCount() const
  {
    return configured_link_loss_count_.load(std::memory_order_acquire);
  }
  uint64_t gripperCommandFailures() const
  {
    return gripper_command_failures_.load(std::memory_order_acquire);
  }

private:
  enum class ReqType
  {
    Configure,
    ResetAllError,
    ServoMoveStart,
    ActGripper,
  };

  struct Request
  {
    ReqType type;
    std::chrono::steady_clock::time_point deadline;
    bool started = false;
    bool done = false;
    RequestResult result{};
    std::condition_variable cv;
  };

  void run();
  void waitUntilWakeOr(std::chrono::steady_clock::time_point deadline);
  bool hasImmediateWork(const StateSnapshot & snap) const;

  void setState(State s);
  bool checkLinkLoss(const StateSnapshot & snap);
  void transitionToOffline(bool preserve_configure);
  void enterStopping(bool from_streaming, bool controller_fault);
  void failPendingRequests(const std::string & reason, bool preserve_configure = false);

  RequestResult submitRequest(ReqType type, std::chrono::milliseconds timeout);
  bool hasPendingActGripperRequest() const;
  std::shared_ptr<Request> popNextValidRequest();
  std::shared_ptr<Request> popNextActGripperRequest();
  void completeRequest(const std::shared_ptr<Request> & req, RequestResult res);

  void handleConfigure(const std::shared_ptr<Request> & req);
  void handleActGripper(const std::shared_ptr<Request> & req, State return_state);
  void handleMoveGripper(State return_state);
  void handleStopping();

  void sendServoJ(const std::array<double, 6> & q_deg, const StateSnapshot & snap);
  void logControllerError(const std::string & method, int code);
  void clearControllerError(const std::string & method);

  Options opts_;
  rclcpp::Logger logger_;
  StateReceiver & state_receiver_;
  InstantWorker & instant_worker_;
  GripperSlot & gripper_slot_;
  const FkChecker & fk_checker_;

  fr_client_library::RobotApi api_;
  SpscRing<JointPoint, 256> ring_;

  sem_t wake_sem_{};
  std::atomic<bool> wake_pending_{false};
  std::atomic<bool> stop_{false};
  std::thread thread_;

  std::atomic<State> state_{State::Offline};
  mutable std::mutex state_mu_;
  std::condition_variable state_cv_;

  std::atomic<GripperGate> gripper_gate_{GripperGate::Idle};
  std::atomic<uint64_t> gripper_pending_gen_{0};
  std::atomic<uint64_t> gripper_confirm_ack_{0};

  std::atomic<bool> deactivate_requested_{false};
  std::atomic<bool> cleanup_requested_{false};
  std::atomic<bool> protective_stop_{false};
  std::atomic<bool> session_fault_stop_{false};
  std::atomic<bool> streaming_unstopped_{false};  // Streaming, and no immediate STOP sent yet
  std::atomic<bool> immediate_stop_sent_{false};  // Stopping owes the second STOP
  std::atomic<uint64_t> configured_link_loss_count_{0};
  std::atomic<uint64_t> gripper_command_failures_{0};

  mutable std::mutex req_mu_;
  std::deque<std::shared_ptr<Request>> req_queue_;

  // CommandWorker-thread-only state:
  std::chrono::steady_clock::time_point last_new_point_time_{};  // Streaming dead band
  bool has_shortened_ = false;
  std::chrono::steady_clock::time_point last_shorten_time_{};
  bool stop_need_instant_stop_ = false;
  std::unordered_map<std::string, int> last_logged_err_;
};

}  // namespace fr_robot_driver
