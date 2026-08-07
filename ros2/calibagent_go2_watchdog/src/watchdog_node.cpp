#include <time.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "calibagent_go2_watchdog/vendor_command_adapter.hpp"
#include "calibagent_go2_watchdog/watchdog_node.hpp"
#include "calibagent_p8_msgs/msg/command_packet.hpp"
#include "calibagent_p8_msgs/msg/command_telemetry.hpp"
#include "calibagent_p8_msgs/msg/runner_heartbeat.hpp"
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

std::uint64_t heartbeat_timeout_ns(double timeout_ms)
{
  constexpr double kNanosecondsPerMillisecond = 1000000.0;
  if (!std::isfinite(timeout_ms) || timeout_ms <= 0.0 ||
    timeout_ms > static_cast<double>(std::numeric_limits<std::uint64_t>::max()) /
    kNanosecondsPerMillisecond)
  {
    throw std::invalid_argument("runner_heartbeat_timeout_ms must be finite and positive");
  }
  return static_cast<std::uint64_t>(timeout_ms * kNanosecondsPerMillisecond);
}

class WatchdogRelayNode final : public rclcpp::Node
{
public:
  WatchdogRelayNode()
  : Node("p8_watchdog_relay"),
    core_(
      declare_parameter<std::string>("boot_id", "P8-SOFTWARE-BOOT"), {0.35, 0.20, 0.40},
      heartbeat_timeout_ns(declare_parameter<double>("runner_heartbeat_timeout_ms", 100.0)))
  {
    const bool use_generic = declare_parameter<bool>("use_generic_twist_adapter", false);
    const auto vendor_topic = declare_parameter<std::string>(
      "vendor_command_topic", use_generic ? "/cmd_vel" : "/api/sport/request");
    std::string expected_message_type;
    if (use_generic) {
      adapter_ = make_generic_twist_adapter(*this, vendor_topic);
      expected_message_type = "geometry_msgs/msg/Twist";
    } else {
#ifdef CALIBAGENT_HAS_UNITREE_VENDOR_ADAPTER
      const auto vendor_lease_id = declare_parameter<std::int64_t>("vendor_lease_id", 0);
      adapter_ = make_unitree_sport_adapter(*this, vendor_topic, vendor_lease_id);
      expected_message_type = "unitree_api/msg/Request";
#else
      throw std::runtime_error(
              "Unitree adapter was not compiled; generic Twist is fake/HIL only");
#endif
    }
    if (adapter_->local_publisher_count() != 1U ||
      adapter_->message_type() != expected_message_type)
    {
      throw std::runtime_error("vendor command adapter violates the single-writer/type contract");
    }
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
    telemetry_ = create_publisher<calibagent_p8_msgs::msg::CommandTelemetry>(
      "/calibagent/p8/command_telemetry", qos);
    commands_ = create_subscription<calibagent_p8_msgs::msg::CommandPacket>(
      "/calibagent/p8/command_packet", qos,
      [this](const calibagent_p8_msgs::msg::CommandPacket::SharedPtr message) {handle(message);});
    heartbeats_ = create_subscription<calibagent_p8_msgs::msg::RunnerHeartbeat>(
      "/calibagent/p8/runner_heartbeat", qos,
      [this](const calibagent_p8_msgs::msg::RunnerHeartbeat::SharedPtr message) {
        handle_heartbeat(message);
      });
    if (!adapter_->publish({0.0, 0.0, 0.0})) {
      throw std::runtime_error("vendor adapter failed its startup StopMove publish");
    }
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {
        core_.tick(monotonic_now_ns());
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
      message->lease_deadline_ns, {message->logical_vx, message->logical_vy, message->logical_wz},
      message->run_id, message->attempt_uid};
    const auto decision = core_.accept(command, received);
    bool published = false;
    std::uint64_t published_ns = 0U;
    if (decision.accepted) {
      published = adapter_->publish(decision.transmitted);
      if (!published) {
        core_.force_technical_abort();
        adapter_->publish({0.0, 0.0, 0.0});
      }
      published_ns = monotonic_now_ns();
    } else {
      core_.force_technical_abort();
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

  void handle_heartbeat(const calibagent_p8_msgs::msg::RunnerHeartbeat::SharedPtr & message)
  {
    const auto received = monotonic_now_ns();
    const RunnerHeartbeat heartbeat{
      message->monotonic_ns, message->boot_id, message->heartbeat_sequence, message->run_id,
      message->attempt_uid, message->lease_id, message->command_sequence_available,
      message->command_sequence, message->lease_deadline_available, message->lease_deadline_ns};
    const auto decision = core_.observe_heartbeat(heartbeat, received);
    if (!decision.accepted && decision.technical_abort_triggered) {
      adapter_->publish({0.0, 0.0, 0.0});
    }
  }

  WatchdogCore core_;
  std::unique_ptr<VendorCommandAdapter> adapter_;
  rclcpp::Publisher<calibagent_p8_msgs::msg::CommandTelemetry>::SharedPtr telemetry_;
  rclcpp::Subscription<calibagent_p8_msgs::msg::CommandPacket>::SharedPtr commands_;
  rclcpp::Subscription<calibagent_p8_msgs::msg::RunnerHeartbeat>::SharedPtr heartbeats_;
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
