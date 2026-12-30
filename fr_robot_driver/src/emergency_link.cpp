#include "fr_robot_driver/emergency_link.hpp"

#include <algorithm>
#include <chrono>
#include <utility>

namespace fr_robot_driver
{
namespace
{
using namespace std::chrono_literals;

constexpr auto kPublishPeriod = 20ms;
constexpr std::chrono::nanoseconds kPeerTimeout =
  std::chrono::milliseconds(EMERGENCY_PEER_TIMEOUT_MS);  // CMakeLists.txt: depends on Fast DDS

int64_t steadyNowNs()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

EmergencyLink::EmergencyLink(
  rclcpp::Node & node, const std::vector<std::string> & peer_topics,
  std::function<bool()> own_emergency)
: own_emergency_(std::move(own_emergency))
{
  cbg_ = node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions sub_options;
  sub_options.callback_group = cbg_;
  for (const auto & topic : peer_topics) {
    auto & peer = *peers_.emplace_back(std::make_unique<Peer>());
    peer.topic = topic;
    peer.sub = node.create_subscription<std_msgs::msg::Bool>(
      topic, rclcpp::QoS(1),
      [&peer](const std_msgs::msg::Bool & msg) {
        peer.last_ok_ns.store(msg.data ? 0 : steadyNowNs(), std::memory_order_release);
      },
      sub_options);
  }
  pub_ = node.create_publisher<std_msgs::msg::Bool>("~/emergency_stop", rclcpp::QoS(1));
  timer_ = node.create_wall_timer(
    kPublishPeriod,
    [this]() {
      std_msgs::msg::Bool msg;
      msg.data = own_emergency_();
      pub_->publish(msg);
    },
    cbg_);
}

bool EmergencyLink::ok(const Peer & peer)
{
  const int64_t last_ok = peer.last_ok_ns.load(std::memory_order_acquire);
  return last_ok != 0 && steadyNowNs() - last_ok <= kPeerTimeout.count();
}

bool EmergencyLink::active() const
{
  return !std::all_of(peers_.begin(), peers_.end(), [](const auto & peer) {return ok(*peer);});
}

std::string EmergencyLink::describe() const
{
  std::string out;
  for (const auto & peer : peers_) {
    if (!ok(*peer)) {
      out += (out.empty() ? "" : ", ") + peer->topic;
    }
  }
  return out;
}
}  // namespace fr_robot_driver
