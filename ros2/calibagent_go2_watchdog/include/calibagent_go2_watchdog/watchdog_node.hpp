#ifndef CALIBAGENT_GO2_WATCHDOG__WATCHDOG_NODE_HPP_
#define CALIBAGENT_GO2_WATCHDOG__WATCHDOG_NODE_HPP_

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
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
  std::string run_id;
  std::string attempt_uid;
};

struct RelayDecision
{
  bool accepted;
  std::array<double, 3> post_transform;
  std::array<double, 3> transmitted;
  std::vector<std::string> reason_codes;
};

struct RunnerHeartbeat
{
  std::uint64_t monotonic_ns;
  std::string boot_id;
  std::uint64_t heartbeat_sequence;
  std::string run_id;
  std::string attempt_uid;
  std::string lease_id;
  bool command_sequence_available;
  std::uint64_t command_sequence;
  bool lease_deadline_available;
  std::uint64_t lease_deadline_ns;
};

struct HeartbeatDecision
{
  bool accepted;
  bool technical_abort_triggered;
  std::string reason_code;
};

class WatchdogCore
{
public:
  explicit WatchdogCore(
    std::string boot_id, std::array<double, 3> absolute_limits,
    std::uint64_t heartbeat_timeout_ns = 100000000ULL)
  : boot_id_(std::move(boot_id)), absolute_limits_(absolute_limits),
    heartbeat_timeout_ns_(heartbeat_timeout_ns)
  {
    if (boot_id_.empty()) {
      throw std::invalid_argument("watchdog boot ID must not be empty");
    }
    if (heartbeat_timeout_ns_ == 0U) {
      throw std::invalid_argument("runner heartbeat timeout must be positive");
    }
    for (double limit : absolute_limits_) {
      if (!std::isfinite(limit) || limit <= 0.0) {
        throw std::invalid_argument("watchdog command limits must be finite and positive");
      }
    }
  }

  SupervisorState state() const noexcept {return state_;}
  bool zero_required() const noexcept {return zero_required_;}
  std::uint64_t last_sequence() const noexcept {return last_sequence_;}
  std::uint64_t last_heartbeat_sequence() const noexcept {return last_heartbeat_sequence_;}
  const std::string & last_fault_reason() const noexcept {return last_fault_reason_;}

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

  bool arm(
    const std::string & lease_id, std::uint64_t lease_deadline_ns, std::uint64_t now_ns,
    const std::string & run_id, const std::string & attempt_uid)
  {
    if (state_ != SupervisorState::READY || lease_id.empty() || run_id.empty() ||
      attempt_uid.empty() || lease_deadline_ns <= now_ns || !heartbeat_fresh(now_ns))
    {
      return false;
    }
    lease_id_ = lease_id;
    arm_lease_deadline_ns_ = lease_deadline_ns;
    run_id_ = run_id;
    attempt_uid_ = attempt_uid;
    state_ = SupervisorState::ARMED_IDLE;
    return true;
  }

  bool begin_execution(
    const std::string & lease_id, const std::string & run_id,
    const std::string & attempt_uid, std::uint64_t now_ns)
  {
    if (state_ != SupervisorState::ARMED_IDLE || lease_id != lease_id_ || run_id != run_id_ ||
      attempt_uid != attempt_uid_ || !heartbeat_fresh(now_ns))
    {
      return false;
    }
    command_seen_in_execution_ = false;
    state_ = SupervisorState::EXECUTING;
    return true;
  }

  HeartbeatDecision observe_heartbeat(
    const RunnerHeartbeat & heartbeat, std::uint64_t receive_ns)
  {
    auto reject = [this](const std::string & reason) {
        const bool active = state_ == SupervisorState::ARMED_IDLE ||
          state_ == SupervisorState::EXECUTING;
        if (active) {
          technical_abort(reason);
        }
        return HeartbeatDecision{false, active, reason};
      };
    if (heartbeat.boot_id != boot_id_) {
      return reject("COMMAND_IDENTITY_MISMATCH");
    }
    if (heartbeat.heartbeat_sequence == 0U ||
      (heartbeat_seen_ && heartbeat.heartbeat_sequence != last_heartbeat_sequence_ + 1U))
    {
      return reject("RUNNER_HEARTBEAT_STALE");
    }
    if (heartbeat.monotonic_ns > receive_ns ||
      receive_ns - heartbeat.monotonic_ns > heartbeat_timeout_ns_)
    {
      return reject("RUNNER_HEARTBEAT_STALE");
    }
    if (state_ == SupervisorState::EXECUTING) {
      if (!command_seen_in_execution_ || heartbeat.run_id != run_id_ ||
        heartbeat.attempt_uid != attempt_uid_ || heartbeat.lease_id != lease_id_)
      {
        return reject("COMMAND_IDENTITY_MISMATCH");
      }
      if (!heartbeat.command_sequence_available ||
        heartbeat.command_sequence != last_sequence_)
      {
        return reject("COMMAND_SEQUENCE_INVALID");
      }
      if (!heartbeat.lease_deadline_available ||
        heartbeat.lease_deadline_ns != command_lease_deadline_ns_)
      {
        return reject("COMMAND_LEASE_EXPIRED");
      }
    } else {
      if (heartbeat.command_sequence_available || heartbeat.lease_deadline_available) {
        return reject("COMMAND_SEQUENCE_INVALID");
      }
      if (state_ == SupervisorState::ARMED_IDLE &&
        ((!heartbeat.run_id.empty() && heartbeat.run_id != run_id_) ||
        (!heartbeat.attempt_uid.empty() && heartbeat.attempt_uid != attempt_uid_) ||
        (!heartbeat.lease_id.empty() && heartbeat.lease_id != lease_id_)))
      {
        return reject("COMMAND_IDENTITY_MISMATCH");
      }
    }
    heartbeat_seen_ = true;
    last_heartbeat_sequence_ = heartbeat.heartbeat_sequence;
    last_heartbeat_monotonic_ns_ = heartbeat.monotonic_ns;
    last_heartbeat_receive_ns_ = receive_ns;
    heartbeat_deadline_ns_ = saturating_add(receive_ns, heartbeat_timeout_ns_);
    return HeartbeatDecision{true, false, ""};
  }

  RelayDecision accept(const RelayCommand & command, std::uint64_t receive_ns)
  {
    const std::array<double, 3> zero{0.0, 0.0, 0.0};
    auto reject = [this, &zero](const std::string & reason) {
        zero_required_ = true;
        return RelayDecision{false, zero, zero, {reason}};
      };
    if (state_ != SupervisorState::EXECUTING) {
      return reject("WATCHDOG_NOT_EXECUTING");
    }
    if (!heartbeat_fresh(receive_ns)) {
      return reject("RUNNER_HEARTBEAT_STALE");
    }
    if (command.boot_id != boot_id_ || command.lease_id != lease_id_ ||
      command.run_id != run_id_ || command.attempt_uid != attempt_uid_)
    {
      return reject("COMMAND_IDENTITY_MISMATCH");
    }
    if (command.sequence != last_sequence_ + 1U) {
      return reject("COMMAND_SEQUENCE_INVALID");
    }
    if (command.monotonic_ns > receive_ns || receive_ns >= command.lease_deadline_ns ||
      command.lease_deadline_ns > arm_lease_deadline_ns_)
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
    command_lease_deadline_ns_ = command.lease_deadline_ns;
    command_seen_in_execution_ = true;
    zero_required_ = false;
    return RelayDecision{true, command.logical, command.logical, {}};
  }

  bool tick(std::uint64_t now_ns)
  {
    if (state_ != SupervisorState::ARMED_IDLE && state_ != SupervisorState::EXECUTING) {
      return false;
    }
    if (now_ns >= arm_lease_deadline_ns_ ||
      (state_ == SupervisorState::EXECUTING && command_seen_in_execution_ &&
      now_ns >= command_lease_deadline_ns_))
    {
      technical_abort("COMMAND_LEASE_EXPIRED");
      return true;
    }
    if (!heartbeat_fresh(now_ns)) {
      technical_abort("RUNNER_HEARTBEAT_STALE");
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
    clear_active_binding();
    return true;
  }

  void latch_safety()
  {
    state_ = SupervisorState::SAFETY_ABORT_LATCHED;
    zero_required_ = true;
    last_fault_reason_ = "SAFETY_ABORT_LATCHED";
    clear_active_binding();
  }

  void force_technical_abort()
  {
    technical_abort("UNCLASSIFIED_INTERNAL_FAULT");
  }

private:
  static std::uint64_t saturating_add(std::uint64_t left, std::uint64_t right) noexcept
  {
    if (right > std::numeric_limits<std::uint64_t>::max() - left) {
      return std::numeric_limits<std::uint64_t>::max();
    }
    return left + right;
  }

  bool heartbeat_fresh(std::uint64_t now_ns) const noexcept
  {
    return heartbeat_seen_ && now_ns < heartbeat_deadline_ns_;
  }

  void clear_active_binding()
  {
    lease_id_.clear();
    run_id_.clear();
    attempt_uid_.clear();
    arm_lease_deadline_ns_ = 0U;
    command_lease_deadline_ns_ = 0U;
    command_seen_in_execution_ = false;
  }

  void technical_abort(const std::string & reason)
  {
    if (state_ == SupervisorState::EXECUTING || state_ == SupervisorState::ARMED_IDLE ||
      state_ == SupervisorState::READY)
    {
      state_ = SupervisorState::TECH_ABORT_DISARMED;
    }
    zero_required_ = true;
    last_fault_reason_ = reason;
    clear_active_binding();
  }

  std::string boot_id_;
  std::array<double, 3> absolute_limits_;
  std::uint64_t heartbeat_timeout_ns_;
  SupervisorState state_{SupervisorState::DISARMED};
  bool zero_required_{true};
  std::string lease_id_;
  std::string run_id_;
  std::string attempt_uid_;
  std::uint64_t arm_lease_deadline_ns_{0};
  std::uint64_t command_lease_deadline_ns_{0};
  bool command_seen_in_execution_{false};
  std::uint64_t last_sequence_{0};
  bool heartbeat_seen_{false};
  std::uint64_t last_heartbeat_sequence_{0};
  std::uint64_t last_heartbeat_monotonic_ns_{0};
  std::uint64_t last_heartbeat_receive_ns_{0};
  std::uint64_t heartbeat_deadline_ns_{0};
  std::string last_fault_reason_;
};

}  // namespace calibagent_go2_watchdog

#endif  // CALIBAGENT_GO2_WATCHDOG__WATCHDOG_NODE_HPP_
