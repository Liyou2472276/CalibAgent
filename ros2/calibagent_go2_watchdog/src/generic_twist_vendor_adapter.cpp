#include "calibagent_go2_watchdog/vendor_command_adapter.hpp"

#include <array>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"

namespace calibagent_go2_watchdog
{

class GenericTwistVendorAdapter final : public VendorCommandAdapter
{
public:
  GenericTwistVendorAdapter(rclcpp::Node & node, const std::string & topic)
  : publisher_(node.create_publisher<geometry_msgs::msg::Twist>(
        topic, rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile())) {}

  bool publish(const std::array<double, 3> & command) override
  {
    geometry_msgs::msg::Twist message;
    message.linear.x = command[0];
    message.linear.y = command[1];
    message.angular.z = command[2];
    publisher_->publish(message);
    return true;
  }

  std::size_t local_publisher_count() const noexcept override {return 1U;}
  std::string message_type() const override {return "geometry_msgs/msg/Twist";}

private:
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
};

std::unique_ptr<VendorCommandAdapter> make_generic_twist_adapter(
  rclcpp::Node & node, const std::string & topic)
{
  return std::make_unique<GenericTwistVendorAdapter>(node, topic);
}

}  // namespace calibagent_go2_watchdog
