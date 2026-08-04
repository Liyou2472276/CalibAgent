#include <time.h>

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include "calibagent_go2_watchdog/vendor_command_adapter.hpp"
#include "calibagent_go2_watchdog/watchdog_node.hpp"
#include "calibagent_p8_msgs/msg/command_packet.hpp"
#include "calibagent_p8_msgs/msg/command_telemetry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace calibagent_go2_watchdog
{

std::uint64_t monotonic_now_ns()
{
  timespec value{};
  if (clock_gettime(CLOCK_MONOTONIC, &value) != 0) {
    throw std::runtime_error("CLOCK_MONOTONIC read failed");
  }
  return static_cast<std::uint64_t>(value.tv_sec) * 1000000000ULL +
         static_cast<std::uint64_t>(value.tv_nsec);
}

class WatchdogRelayNode final : public rclcpp::Node
{
public:
  WatchdogRelayNode()
  : Node("p8_watchdog_relay"),
    core_(declare_parameter<std::string>("boot_id", "P8-SOFTWARE-BOOT"), {0.35, 0.20, 0.40})
  {
    const bool use_generic = declare_parameter<bool>("use_generic_twist_adapter", false);
    if (!use_generic) {
      throw std::runtime_error(
              "no pinned Unitree adapter is available; explicitly select generic Twist only for fake/HIL");
    }
    const auto vendor_topic = declare_parameter<std::string>("vendor_command_topic", "/cmd_vel");
    adapter_ = make_generic_twist_adapter(*this, vendor_topic);
    if (adapter_->local_publisher_count() != 1U || adapter_->message_type() != "geometry_msgs/msg/Twist") {
      throw std::runtime_error("vendor command adapter violates the single-writer/type contract");
    }
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
    telemetry_ = create_publisher<calibagent_p8_msgs::msg::CommandTelemetry>(
      "/calibagent/p8/command_telemetry", qos);
    commands_ = create_subscription<calibagent_p8_msgs::msg::CommandPacket>(
      "/calibagent/p8/command_packet", qos,
      [this](const calibagent_p8_msgs::msg::CommandPacket::SharedPtr message) {handle(message);});
    adapter_->publish({0.0, 0.0, 0.0});
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {
        if (core_.zero_required()) {
          adapter_->publish({0.0, 0.0, 0.0});
        }
      });
  }

private:
  void handle(const calibagent_p8_msgs::msg::CommandPacket::SharedPtr & message)
  {
    const auto received = monotonic_now_ns();
    const RelayCommand command{
      message->boot_id, message->sequence, message->monotonic_ns, message->lease_id,
      message->lease_deadline_ns, {message->logical_vx, message->logical_vy, message->logical_wz}};
    const auto decision = core_.accept(command, received);
    bool published = false;
    std::uint64_t published_ns = 0U;
    if (decision.accepted) {
      published = adapter_->publish(decision.transmitted);
      published_ns = monotonic_now_ns();
    } else {
      adapter_->publish({0.0, 0.0, 0.0});
      published_ns = monotonic_now_ns();
    }
    calibagent_p8_msgs::msg::CommandTelemetry telemetry;
    telemetry.source_stamp = now();
    telemetry.requested_monotonic_ns = message->monotonic_ns;
    telemetry.relay_receive_monotonic_ns = received;
    telemetry.published_monotonic_ns = published_ns;
    telemetry.boot_id = message->boot_id;
    telemetry.sequence = message->sequence;
    telemetry.logical_vx = message->logical_vx;
    telemetry.logical_vy = message->logical_vy;
    telemetry.logical_wz = message->logical_wz;
    telemetry.post_transform_vx = decision.post_transform[0];
    telemetry.post_transform_vy = decision.post_transform[1];
    telemetry.post_transform_wz = decision.post_transform[2];
    telemetry.transmitted_vx = decision.transmitted[0];
    telemetry.transmitted_vy = decision.transmitted[1];
    telemetry.transmitted_wz = decision.transmitted[2];
    telemetry.transform_id = "IDENTITY";
    telemetry.transform_sha256 = std::string(64U, '0');
    telemetry.accepted = decision.accepted && published;
    telemetry.reason_codes = decision.reason_codes;
    telemetry_->publish(telemetry);
  }

  WatchdogCore core_;
  std::unique_ptr<VendorCommandAdapter> adapter_;
  rclcpp::Publisher<calibagent_p8_msgs::msg::CommandTelemetry>::SharedPtr telemetry_;
  rclcpp::Subscription<calibagent_p8_msgs::msg::CommandPacket>::SharedPtr commands_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace calibagent_go2_watchdog

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<calibagent_go2_watchdog::WatchdogRelayNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("p8_watchdog_relay"), "%s", error.what());
    rclcpp::shutdown();
    return 2;
  }
  rclcpp::shutdown();
  return 0;
}
