#ifndef CALIBAGENT_GO2_WATCHDOG__VENDOR_COMMAND_ADAPTER_HPP_
#define CALIBAGENT_GO2_WATCHDOG__VENDOR_COMMAND_ADAPTER_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"

namespace calibagent_go2_watchdog
{

class VendorCommandAdapter
{
public:
  virtual ~VendorCommandAdapter() = default;
  virtual bool publish(const std::array<double, 3> & command) = 0;
  virtual std::size_t local_publisher_count() const noexcept = 0;
  virtual std::string message_type() const = 0;
};

std::unique_ptr<VendorCommandAdapter> make_generic_twist_adapter(
  rclcpp::Node & node, const std::string & topic);

#ifdef CALIBAGENT_HAS_UNITREE_VENDOR_ADAPTER
std::unique_ptr<VendorCommandAdapter> make_unitree_sport_adapter(
  rclcpp::Node & node, const std::string & topic, std::int64_t vendor_lease_id);
#endif

}  // namespace calibagent_go2_watchdog

#endif  // CALIBAGENT_GO2_WATCHDOG__VENDOR_COMMAND_ADAPTER_HPP_
