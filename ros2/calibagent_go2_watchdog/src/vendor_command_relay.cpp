#include "calibagent_go2_watchdog/watchdog_node.hpp"

// Relay safety semantics live in the header-only WatchdogCore so the exact
// command/lease/fault behavior is exercised without a ROS graph in unit tests.
