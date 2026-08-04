#include <gtest/gtest.h>

#include <array>
#include <stdexcept>

#include "calibagent_go2_watchdog/watchdog_node.hpp"

using calibagent_go2_watchdog::RelayCommand;
using calibagent_go2_watchdog::SupervisorState;
using calibagent_go2_watchdog::WatchdogCore;

TEST(WatchdogCore, RequiresReadyArmAndBeginBeforeCommand)
{
  WatchdogCore core("boot", {0.35, 0.20, 0.40});
  RelayCommand command{"boot", 1U, 100U, "lease", 500U, {0.1, 0.0, 0.0}};
  EXPECT_FALSE(core.accept(command, 110U).accepted);
  EXPECT_TRUE(core.set_ready(true, true, true));
  EXPECT_TRUE(core.arm("lease", 500U, 90U));
  EXPECT_TRUE(core.begin_execution("lease"));
  EXPECT_TRUE(core.accept(command, 110U).accepted);
  EXPECT_EQ(core.last_sequence(), 1U);
}

TEST(WatchdogCore, RejectsSequenceIdentityLeaseAndEnvelope)
{
  WatchdogCore core("boot", {0.35, 0.20, 0.40});
  ASSERT_TRUE(core.set_ready(true, true, true));
  ASSERT_TRUE(core.arm("lease", 500U, 90U));
  ASSERT_TRUE(core.begin_execution("lease"));
  EXPECT_FALSE(core.accept({"other", 1U, 100U, "lease", 500U, {0.1, 0.0, 0.0}}, 110U).accepted);
  EXPECT_FALSE(core.accept({"boot", 2U, 100U, "lease", 500U, {0.1, 0.0, 0.0}}, 110U).accepted);
  EXPECT_FALSE(core.accept({"boot", 1U, 100U, "lease", 500U, {0.4, 0.0, 0.0}}, 110U).accepted);
  EXPECT_TRUE(core.zero_required());
}

TEST(WatchdogCore, DeadlineFaultZerosAndLatchesTechnicalAbort)
{
  WatchdogCore core("boot", {0.35, 0.20, 0.40});
  ASSERT_TRUE(core.set_ready(true, true, true));
  ASSERT_TRUE(core.arm("lease", 500U, 90U));
  ASSERT_TRUE(core.begin_execution("lease"));
  EXPECT_TRUE(core.tick(501U, 600U));
  EXPECT_EQ(core.state(), SupervisorState::TECH_ABORT_DISARMED);
  EXPECT_TRUE(core.zero_required());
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
