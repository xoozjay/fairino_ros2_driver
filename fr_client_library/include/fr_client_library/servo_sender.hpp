// Streams ServoJ commands to the controller from its own (non-realtime) thread.
//
// How the firmware plays ServoJ (docs/sdk_quirks.md S1, S14-S18): every call is one straight
// segment of cmdT between consecutive targets, queued in a 255-entry buffer and played back at
// 1 kHz by the controller's own clock.
//
//  * Zero host-side buffering delay: enqueue() pushes to a wait-free SPSC queue and wakes the
//    sender thread at once. The thread sends every queued segment immediately in order (no prefill,
//    no lead window, no separate host timer). The SPSC queue only absorbs brief network jitter.
//  * Drift relief (options.queue_depth, options.relief_cooldown_ms): the controller plays segments
//    about 1000 ppm slower than the host sends them, so the firmware queue would grow over long
//    motions (S17). While mc_queue_len is 0, segments go out with the nominal cmd_t_ms; whenever it
//    is above 0 (and cmd_t_ms > 1), a segment is sent with (cmd_t_ms - 1) ms, followed by a
//    relief_cooldown_ms (default 192 ms) cooldown before shortening again.
//  * Idle pause (options.at_rest): while the arm stands, nothing is sent (sdk_quirks S18). As soon
//    as the next target is bit for bit the one sent last and the state frames show the arm there,
//    the stream pauses (no ServoMoveEnd); the queue drains and the robot holds. The first command
//    that differs is sent immediately with no prefill. The controller holds back gripper commands
//    while ServoJ flows (G8), so they need the pause.
//
// Stopping the stream does not stop the robot: what is queued still runs. Use STOP (8080).
//
// The sender owns its own XML-RPC connection, so ServoMoveStart/ServoJ/ServoMoveEnd are strictly
// ordered on one connection. Use a separate RobotApi for everything else (e.g. reset_error).
#pragma once

#include <semaphore.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <thread>

#include "fr_client_library/robot_api.hpp"
#include "fr_client_library/spsc_queue.hpp"

namespace fr_client_library
{
// Current firmware queue depth (state frame mc_queue_len); nullopt when unknown or stale. Called
// from the sender thread before sending a segment, so it must be thread-safe and cheap.
using QueueDepthFn = std::function<std::optional<int>()>;
// Do fresh state frames show the arm at this position? Same calling rules as QueueDepthFn.
using AtRestFn = std::function<bool(const JointArray & target_deg)>;

struct ServoSenderOptions
{
  int cmd_t_ms = 8;  // ServoJ's cmdT: whole ms in [1, 1000]; sdk_quirks S2: start at 125 Hz
  // The request timeout is the longest a stuck call can keep the stream silent. Measured on
  // hardware: 3.8 ms mean, 7.7 ms max (sdk_quirks S17); a full firmware queue holds a call for one
  // cmdT (S16).
  HttpOptions http{1000, 100};
  // Firmware queue depth feedback for drift relief. Empty: always send nominal cmd_t_ms.
  QueueDepthFn queue_depth;
  // Called from the sender thread with the firmware queue depth whenever a segment is sent with
  // cmd_t_ms - 1. Empty: nothing.
  std::function<void(int depth)> on_shorten;
  // Minimum interval between consecutive cmdT-1ms relief segments; 0 disables the cooldown.
  int relief_cooldown_ms = 192;
  // SCHED_FIFO priority (1..99) for the sender thread; 0 leaves the scheduler alone. Needs
  // CAP_SYS_NICE or an rtprio limit; if refused the sender runs normally (realtimeGranted()).
  int rt_priority = 0;
  // Idle pause (see above). Empty: the stream never pauses.
  AtRestFn at_rest;
};

class ServoSender
{
public:
  static constexpr std::size_t kQueueCapacity = 64;  // host side; 512 ms at 8 ms

  ServoSender(std::string ip, uint16_t port = 20003, ServoSenderOptions options = {});
  ~ServoSender();
  ServoSender(const ServoSender &) = delete;
  ServoSender & operator=(const ServoSender &) = delete;

  // Connects, calls ServoMoveStart and starts the sender thread.
  // `initial_deg` must be the robot's *actual* joint position (from a validated state frame,
  // never zeros: docs R3). Throws std::invalid_argument for bad options or non-finite input.
  ApiStatus start(const JointArray & initial_deg);

  // Stops the thread (commands still waiting on the host are dropped), then calls ServoMoveEnd.
  // Neither empties the firmware queue and neither means "the robot stopped".
  ApiStatus stop();

  bool running() const {return running_.load();}
  // True if options.rt_priority was requested and the scheduler accepted it (valid after start()).
  bool realtimeGranted() const {return rt_granted_.load();}
  // None while healthy; the transport error that ended the thread otherwise.
  ApiError commError() const {return comm_error_.load();}

  // Realtime side, wait-free: the next segment. False (not queued) if the sender is not running,
  // the value is non-finite, or the host queue is full (treat as a communication problem).
  bool enqueue(const JointArray & joint_deg);

  // Paused because the arm stands (options.at_rest); nothing is being sent.
  bool paused() const {return paused_.load();}

  // ROBOT_FAULT / ESTOP: send nothing and discard what is queued on the host, until the next
  // start() (after the operator has cleared the fault: a fresh session).
  void halt();

private:
  struct Command
  {
    JointArray q{};
  };

  void run();
  void stream();
  void waitForWork();
  void wake();
  int segmentCmdTMs();
  bool send(const JointArray & q, int seg_cmd_t_ms);  // false: transport error, the thread must end

  ServoSenderOptions options_;
  RobotApi api_;
  std::thread thread_;
  SpscQueue<Command, kQueueCapacity> queue_;
  sem_t sem_{};
  JointArray standing_{};

  std::atomic<bool> stop_{false};
  std::atomic<bool> running_{false};
  std::atomic<bool> halted_{false};
  std::atomic<ApiError> comm_error_{ApiError::None};
  std::atomic<bool> rt_granted_{false};
  std::atomic<bool> paused_{false};

  // Sender thread only.
  JointArray last_sent_{};
  bool have_last_sent_ = false;
  std::chrono::steady_clock::time_point last_shorten_{};
  bool have_last_shorten_ = false;
};

}  // namespace fr_client_library
