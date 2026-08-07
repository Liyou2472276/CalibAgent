#include "calibagent_go2_watchdog/vendor_command_adapter.hpp"

#include <array>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "calibagent_go2_watchdog/unitree_wire_contract.hpp"
#include "unitree_api/msg/request.hpp"

namespace calibagent_go2_watchdog
{

class UnitreeSportVendorAdapter final : public VendorCommandAdapter
{
public:
  UnitreeSportVendorAdapter(
    rclcpp::Node & node, const std::string & topic, std::int64_t vendor_lease_id)
  : vendor_lease_id_(vendor_lease_id)
  {
    if (topic.empty() || vendor_lease_id < 0) {
      throw std::invalid_argument("Unitree topic cannot be empty and lease ID cannot be negative");
    }
    const auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
    publisher_ = node.create_publisher<unitree_api::msg::Request>(topic, qos);
  }

  bool publish(const std::array<double, 3> & command) override
  {
    std::lock_guard<std::mutex> guard(mutex_);
    if (next_request_id_ == std::numeric_limits<std::int64_t>::max()) {
      return false;
    }
    std::optional<UnitreeRequestFields> fields;
    try {
      fields.emplace(make_unitree_request_fields(command, vendor_lease_id_));
    } catch (const std::invalid_argument &) {
      return false;
    }

    // Always construct a fresh message.  Unitree's sample mutates a reusable
    // Request, and StopMove otherwise retains the preceding Move parameter.
    unitree_api::msg::Request message;
    message.header.identity.id = next_request_id_++;
    message.header.identity.api_id = fields->api_id;
    message.header.lease.id = fields->lease_id;
    message.header.policy.priority = 0;
    message.header.policy.noreply = false;
    message.parameter = fields->parameter;
    message.binary.clear();
    publisher_->publish(message);
    return true;
  }

  std::size_t local_publisher_count() const noexcept override {return 1U;}
  std::string message_type() const override {return "unitree_api/msg/Request";}

private:
  std::int64_t vendor_lease_id_;
  std::int64_t next_request_id_{1};
  std::mutex mutex_;
  rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr publisher_;
};

std::unique_ptr<VendorCommandAdapter> make_unitree_sport_adapter(
  rclcpp::Node & node, const std::string & topic, std::int64_t vendor_lease_id)
{
  return std::make_unique<UnitreeSportVendorAdapter>(node, topic, vendor_lease_id);
}

}  // namespace calibagent_go2_watchdog
