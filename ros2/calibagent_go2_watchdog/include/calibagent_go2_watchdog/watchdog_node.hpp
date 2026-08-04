#ifndef CALIBAGENT_GO2_WATCHDOG__WATCHDOG_NODE_HPP_
#define CALIBAGENT_GO2_WATCHDOG__WATCHDOG_NODE_HPP_

#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace calibagent_go2_watchdog
{

enum class SupervisorState
{
  DISARMED,
  READY,
  ARMED_IDLE,
  EXECUTING,
  TECH_ABORT_DISARMED,
  SAFETY_ABORT_LATCHED
};

struct RelayCommand
{
  std::string boot_id;
  std::uint64_t sequence;
  std::uint64_t monotonic_ns;
  std::string lease_id;
  std::uint64_t lease_deadline_ns;
  std::array<double, 3> logical;
};

struct RelayDecision
{
  bool accepted;
  std::array<double, 3> post_transform;
  std::array<double, 3> transmitted;
  std::vector<std::string> reason_codes;
};

class WatchdogCore
{
public:
  explicit WatchdogCore(std::string boot_id, std::array<double, 3> absolute_limits)
  : boot_id_(std::move(boot_id)), absolute_limits_(absolute_limits)
  {
    for (double limit : absolute_limits_) {
      if (!std::isfinite(limit) || limit <= 0.0) {
        throw std::invalid_argument("watchdog command limits must be finite and positive");
      }
    }
  }

  SupervisorState state() const noexcept {return state_;}
  bool zero_required() const noexcept {return zero_required_;}
  std::uint64_t last_sequence() const noexcept {return last_sequence_;}

  bool set_ready(bool graph_ok, bool health_ok, bool single_writer)
  {
    if (state_ != SupervisorState::DISARMED) {
      return false;
    }
    if (!(graph_ok && health_ok && single_writer && zero_required_)) {
      return false;
    }
    state_ = SupervisorState::READY;
    return true;
  }

  bool arm(const std::string & lease_id, std::uint64_t lease_deadline_ns, std::uint64_t now_ns)
  {
    if (state_ != SupervisorState::READY || lease_id.empty() || lease_deadline_ns <= now_ns) {
      return false;
    }
    lease_id_ = lease_id;
    lease_deadline_ns_ = lease_deadline_ns;
    state_ = SupervisorState::ARMED_IDLE;
    return true;
  }

  bool begin_execution(const std::string & lease_id)
  {
    if (state_ != SupervisorState::ARMED_IDLE || lease_id != lease_id_) {
      return false;
    }
    state_ = SupervisorState::EXECUTING;
    return true;
  }

  RelayDecision accept(const RelayCommand & command, std::uint64_t receive_ns)
  {
    const std::array<double, 3> zero{0.0, 0.0, 0.0};
    auto reject = [&zero](const std::string & reason) {
        return RelayDecision{false, zero, zero, {reason}};
      };
    if (state_ != SupervisorState::EXECUTING) {
      return reject("WATCHDOG_NOT_EXECUTING");
    }
    if (command.boot_id != boot_id_ || command.lease_id != lease_id_) {
      return reject("COMMAND_IDENTITY_MISMATCH");
    }
    if (command.sequence != last_sequence_ + 1U) {
      return reject("COMMAND_SEQUENCE_INVALID");
    }
    if (command.monotonic_ns > receive_ns || receive_ns >= command.lease_deadline_ns ||
      command.lease_deadline_ns != lease_deadline_ns_)
    {
      zero_required_ = true;
      return reject("COMMAND_LEASE_EXPIRED");
    }
    for (std::size_t index = 0; index < command.logical.size(); ++index) {
      if (!std::isfinite(command.logical[index]) ||
        std::abs(command.logical[index]) > absolute_limits_[index])
      {
        zero_required_ = true;
        return reject("WIRE_COMMAND_OUT_OF_ENVELOPE");
      }
    }
    last_sequence_ = command.sequence;
    zero_required_ = false;
    return RelayDecision{true, command.logical, command.logical, {}};
  }

  bool tick(std::uint64_t now_ns, std::uint64_t heartbeat_deadline_ns)
  {
    if (state_ == SupervisorState::EXECUTING &&
      (now_ns >= lease_deadline_ns_ || now_ns >= heartbeat_deadline_ns))
    {
      state_ = SupervisorState::TECH_ABORT_DISARMED;
      zero_required_ = true;
      lease_id_.clear();
      return true;
    }
    return false;
  }

  bool complete()
  {
    if (state_ != SupervisorState::EXECUTING && state_ != SupervisorState::ARMED_IDLE) {
      return false;
    }
    state_ = SupervisorState::DISARMED;
    zero_required_ = true;
    lease_id_.clear();
    return true;
  }

  void latch_safety()
  {
    state_ = SupervisorState::SAFETY_ABORT_LATCHED;
    zero_required_ = true;
    lease_id_.clear();
  }

private:
  std::string boot_id_;
  std::array<double, 3> absolute_limits_;
  SupervisorState state_{SupervisorState::DISARMED};
  bool zero_required_{true};
  std::string lease_id_;
  std::uint64_t lease_deadline_ns_{0};
  std::uint64_t last_sequence_{0};
};

}  // namespace calibagent_go2_watchdog

#endif  // CALIBAGENT_GO2_WATCHDOG__WATCHDOG_NODE_HPP_
