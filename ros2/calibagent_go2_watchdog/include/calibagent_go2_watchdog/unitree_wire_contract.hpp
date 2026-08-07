#ifndef CALIBAGENT_GO2_WATCHDOG__UNITREE_WIRE_CONTRACT_HPP_
#define CALIBAGENT_GO2_WATCHDOG__UNITREE_WIRE_CONTRACT_HPP_

#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>

namespace calibagent_go2_watchdog
{

constexpr std::int64_t kUnitreeSportApiStopMove = 1003;
constexpr std::int64_t kUnitreeSportApiMove = 1008;

struct UnitreeRequestFields
{
  std::int64_t api_id;
  std::int64_t lease_id;
  std::string parameter;
  bool zero_action;
};

inline double normalize_wire_zero(double value)
{
  return value == 0.0 ? 0.0 : value;
}

inline std::string encode_unitree_move_parameter(const std::array<double, 3> & command)
{
  for (const double value : command) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument("Unitree Move command must be finite");
    }
  }
  std::ostringstream stream;
  stream.imbue(std::locale::classic());
  stream << std::setprecision(std::numeric_limits<double>::max_digits10)
         << "{\"x\":" << normalize_wire_zero(command[0])
         << ",\"y\":" << normalize_wire_zero(command[1])
         << ",\"z\":" << normalize_wire_zero(command[2]) << "}";
  return stream.str();
}

inline UnitreeRequestFields make_unitree_request_fields(
  const std::array<double, 3> & command, std::int64_t vendor_lease_id)
{
  for (const double value : command) {
    if (!std::isfinite(value)) {
      throw std::invalid_argument("Unitree command must be finite");
    }
  }
  const bool zero = command[0] == 0.0 && command[1] == 0.0 && command[2] == 0.0;
  if (zero) {
    // StopMove is API 1003 and deliberately carries no stale Move JSON.  The
    // priority zero lane must remain available after a motion lease expires.
    return UnitreeRequestFields{kUnitreeSportApiStopMove, 0, "", true};
  }
  if (vendor_lease_id <= 0) {
    throw std::invalid_argument("Unitree Move requires a positive vendor lease ID");
  }
  return UnitreeRequestFields{
    kUnitreeSportApiMove, vendor_lease_id, encode_unitree_move_parameter(command), false};
}

}  // namespace calibagent_go2_watchdog

#endif  // CALIBAGENT_GO2_WATCHDOG__UNITREE_WIRE_CONTRACT_HPP_
