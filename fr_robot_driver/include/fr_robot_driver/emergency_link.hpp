// Shares the emergency stop between the machines (control boxes) of a cell.
#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

namespace fr_robot_driver
{
// Each driver keeps publishing on ~/emergency_stop whether its own machine is in an emergency, and
// listens to its peers. A silent peer counts as an emergency: the driver, the host or the network is
// gone, and nobody knows what that machine does.
class EmergencyLink
{
public:
  // own_emergency must not include the peers' emergencies: machines that pass on each other's
  // emergency could never leave it.
  EmergencyLink(
    rclcpp::Node & node, const std::vector<std::string> & peer_topics,
    std::function<bool()> own_emergency);

  // Whether a peer is in an emergency. Wait-free. False without peers.
  bool active() const;
  // The topics of the peers that active() is about; empty = none.
  std::string describe() const;

private:
  struct Peer
  {
    std::string topic;
    std::atomic<int64_t> last_ok_ns{0};  // steady clock; 0 = reports an emergency or never heard
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub;
  };

  static bool ok(const Peer & peer);

  std::vector<std::unique_ptr<Peer>> peers_;
  std::function<bool()> own_emergency_;
  rclcpp::CallbackGroup::SharedPtr cbg_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace fr_robot_driver
