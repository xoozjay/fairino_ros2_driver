// SCHED_FIFO for the threads that send ServoJ and STOP.
#pragma once

#include <pthread.h>
#include <sched.h>

#include <cstring>

#include "rclcpp/logger.hpp"
#include "rclcpp/logging.hpp"

namespace fr_robot_driver
{
// Applies to the calling thread; 0 leaves it alone. Without permission the thread keeps running at
// normal priority.
inline void setFifoPriority(int priority, const rclcpp::Logger & logger, const char * thread_name)
{
  if (priority <= 0) {
    return;
  }
  sched_param sp{};
  sp.sched_priority = priority;
  const int rc = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
  if (rc != 0) {
    RCLCPP_WARN(
      logger, "Failed to set SCHED_FIFO priority %d on %s: %s", priority, thread_name,
      std::strerror(rc));
  }
}

}  // namespace fr_robot_driver
