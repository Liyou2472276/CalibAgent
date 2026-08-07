#include <gtest/gtest.h>

#include <array>
#include <limits>
#include <stdexcept>
#include <string>

#include "calibagent_go2_watchdog/watchdog_node.hpp"
#include "calibagent_go2_watchdog/unitree_wire_contract.hpp"

using calibagent_go2_watchdog::RelayCommand;
using calibagent_go2_watchdog::RunnerHeartbeat;
using calibagent_go2_watchdog::SupervisorState;
using calibagent_go2_watchdog::WatchdogCore;
using calibagent_go2_watchdog::kUnitreeSportApiMove;
using calibagent_go2_watchdog::kUnitreeSportApiStopMove;
using calibagent_go2_watchdog::make_unitree_request_fields;

namespace
{

void prime_process_heartbeat(WatchdogCore & core, std::uint64_t sequence = 1U)
{
  const auto decision = core.observe_heartbeat(
    RunnerHeartbeat{80U, "boot", sequence, "", "", "", false, 0U, false, 0U}, 90U);
  ASSERT_TRUE(decision.accepted);
}

void arm_and_begin(WatchdogCore & core)
{
  prime_process_heartbeat(core);
  ASSERT_TRUE(core.set_ready(true, true, true));
  ASSERT_TRUE(core.arm("lease", 500U, 90U, "run", "attempt"));
  ASSERT_TRUE(core.begin_execution("lease", "run", "attempt", 95U));
}

RelayCommand command(
  std::uint64_t sequence = 1U, std::uint64_t monotonic_ns = 100U,
  std::uint64_t lease_deadline_ns = 500U)
{
  return RelayCommand{
    "boot", sequence, monotonic_ns, "lease", lease_deadline_ns, {0.1, 0.0, 0.0},
    "run", "attempt"};
}

}  // namespace

TEST(WatchdogCore, RequiresReadyArmAndBeginBeforeCommand)
{
  WatchdogCore core("boot", {0.35, 0.20, 0.40});
  RelayCommand first_command = command();
  EXPECT_FALSE(core.accept(first_command, 110U).accepted);
  prime_process_heartbeat(core);
  EXPECT_TRUE(core.set_ready(true, true, true));
  EXPECT_TRUE(core.arm("lease", 500U, 90U, "run", "attempt"));
  EXPECT_TRUE(core.begin_execution("lease", "run", "attempt", 95U));
  EXPECT_TRUE(core.accept(first_command, 110U).accepted);
  EXPECT_EQ(core.last_sequence(), 1U);
}

TEST(WatchdogCore, RejectsSequenceIdentityLeaseAndEnvelope)
{
  WatchdogCore core("boot", {0.35, 0.20, 0.40});
  arm_and_begin(core);
  auto wrong_boot = command();
  wrong_boot.boot_id = "other";
  EXPECT_FALSE(core.accept(wrong_boot, 110U).accepted);
  EXPECT_FALSE(core.accept(command(2U), 110U).accepted);
  auto out_of_envelope = command();
  out_of_envelope.logical = {0.4, 0.0, 0.0};
  EXPECT_FALSE(core.accept(out_of_envelope, 110U).accepted);
  EXPECT_TRUE(core.zero_required());
}

TEST(WatchdogCore, DeadlineFaultZerosAndLatchesTechnicalAbort)
{
  WatchdogCore core("boot", {0.35, 0.20, 0.40}, 1000U);
  arm_and_begin(core);
  ASSERT_TRUE(core.accept(command(1U, 100U, 300U), 110U).accepted);
  EXPECT_TRUE(core.tick(301U));
  EXPECT_EQ(core.state(), SupervisorState::TECH_ABORT_DISARMED);
  EXPECT_TRUE(core.zero_required());
  EXPECT_EQ(core.last_fault_reason(), "COMMAND_LEASE_EXPIRED");
}

TEST(WatchdogCore, SafetyLatchCannotBeClearedByComplete)
{
  WatchdogCore core("boot", {0.35, 0.20, 0.40});
  core.latch_safety();
  EXPECT_EQ(core.state(), SupervisorState::SAFETY_ABORT_LATCHED);
  EXPECT_FALSE(core.complete());
  EXPECT_EQ(core.state(), SupervisorState::SAFETY_ABORT_LATCHED);
}

TEST(WatchdogCore, InvalidLimitsFailConstruction)
{
  EXPECT_THROW(WatchdogCore("boot", {0.0, 0.2, 0.4}), std::invalid_argument);
}

TEST(WatchdogCore, ForcedTechnicalAbortMakesZeroSticky)
{
  WatchdogCore core("boot", {0.35, 0.20, 0.40});
  arm_and_begin(core);
  core.force_technical_abort();
  EXPECT_EQ(core.state(), SupervisorState::TECH_ABORT_DISARMED);
  EXPECT_TRUE(core.zero_required());
  EXPECT_FALSE(core.complete());
}

TEST(WatchdogCore, RequiresFreshHeartbeatBeforeArm)
{
  WatchdogCore core("boot", {0.35, 0.20, 0.40}, 100U);
  ASSERT_TRUE(core.set_ready(true, true, true));
  EXPECT_FALSE(core.arm("lease", 500U, 90U, "run", "attempt"));

  const auto stale = core.observe_heartbeat(
    RunnerHeartbeat{1U, "boot", 1U, "", "", "", false, 0U, false, 0U}, 102U);
  EXPECT_FALSE(stale.accepted);
}

TEST(WatchdogCore, HeartbeatMustMatchAcceptedCommandAndLease)
{
  WatchdogCore core("boot", {0.35, 0.20, 0.40}, 1000U);
  arm_and_begin(core);
  ASSERT_TRUE(core.accept(command(1U, 100U, 300U), 110U).accepted);

  const auto accepted = core.observe_heartbeat(
    RunnerHeartbeat{
      115U, "boot", 2U, "run", "attempt", "lease", true, 1U, true, 300U},
    120U);
  EXPECT_TRUE(accepted.accepted);
  EXPECT_EQ(core.last_heartbeat_sequence(), 2U);

  const auto wrong_sequence = core.observe_heartbeat(
    RunnerHeartbeat{
      125U, "boot", 3U, "run", "attempt", "lease", true, 2U, true, 300U},
    130U);
  EXPECT_FALSE(wrong_sequence.accepted);
  EXPECT_TRUE(wrong_sequence.technical_abort_triggered);
  EXPECT_EQ(wrong_sequence.reason_code, "COMMAND_SEQUENCE_INVALID");
  EXPECT_EQ(core.state(), SupervisorState::TECH_ABORT_DISARMED);
  EXPECT_TRUE(core.zero_required());
}

TEST(WatchdogCore, HeartbeatTimeoutIsStickyTechnicalAbort)
{
  WatchdogCore core("boot", {0.35, 0.20, 0.40}, 100U);
  arm_and_begin(core);
  EXPECT_FALSE(core.tick(189U));
  EXPECT_TRUE(core.tick(190U));
  EXPECT_EQ(core.state(), SupervisorState::TECH_ABORT_DISARMED);
  EXPECT_EQ(core.last_fault_reason(), "RUNNER_HEARTBEAT_STALE");
  EXPECT_TRUE(core.zero_required());
}

TEST(UnitreeWireContract, DistinguishesMoveZeroFromStopMove)
{
  const auto move = make_unitree_request_fields({0.1, -0.0, 0.2}, 77);
  EXPECT_EQ(move.api_id, kUnitreeSportApiMove);
  EXPECT_EQ(move.lease_id, 77);
  EXPECT_FALSE(move.zero_action);
  EXPECT_NE(move.parameter.find("\"x\":"), std::string::npos);
  EXPECT_NE(move.parameter.find("\"y\":0"), std::string::npos);

  const auto stop = make_unitree_request_fields({0.0, -0.0, 0.0}, 77);
  EXPECT_EQ(stop.api_id, kUnitreeSportApiStopMove);
  EXPECT_EQ(stop.lease_id, 0);
  EXPECT_TRUE(stop.zero_action);
  EXPECT_TRUE(stop.parameter.empty());
}

TEST(UnitreeWireContract, RejectsNonfiniteAndUnleasedMotion)
{
  EXPECT_THROW(
    make_unitree_request_fields({0.1, 0.0, 0.0}, 0), std::invalid_argument);
  EXPECT_THROW(
    make_unitree_request_fields(
      {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}, 1),
    std::invalid_argument);
}
