from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.unit.hardware.go2.test_navigation_controller_state import controller_config

from calibagent.hardware.go2.nav_runner import (
    NavigationEpisodeConfig,
    NavigationTerminalFlags,
    build_nav_plan,
    execute_navigation_command_session,
    resolve_navigation_terminal,
)
from calibagent.hardware.go2.schedule import generate_nav_schedule


class FakeCommandSession:
    def __init__(self, states):
        self.states = list(states)
        self.proposals = []
        self.deadlines = []
        self.stabilizations = []
        self.terminal = None

    def snapshot(self):
        return self.states.pop(0)

    def publish_tick(self, proposal, *, controller_cut_monotonic_ns, scheduler_deadline_ns):
        self.proposals.append((proposal, controller_cut_monotonic_ns))
        self.deadlines.append(scheduler_deadline_ns)
        return object()

    def stabilize_zero(self, *, duration_s, first_deadline_ns):
        self.stabilizations.append((duration_s, first_deadline_ns))
        return first_deadline_ns, first_deadline_ns + round(duration_s * 1e9)

    def assess_online_serious_event(self, reason):
        return False

    def close(self, terminal_reason):
        self.terminal = ("close", terminal_reason)
        return SimpleNamespace(commit=SimpleNamespace(event_sha256="c" * 64))

    def abort(self, reason, *, kind, serious=False):
        self.terminal = ("abort", reason, kind, serious)
        return SimpleNamespace(commit=SimpleNamespace(event_sha256="c" * 64))


@pytest.mark.parametrize(
    ("role", "blocks", "calibration", "validation", "episodes"),
    [("DEV", 5, 510, 320, 80), ("CONFIRM", 30, 3060, 1920, 480)],
)
def test_nav_plan_exact_cardinality(role, blocks, calibration, validation, episodes) -> None:
    rows = generate_nav_schedule(
        dataset_role=role,
        run_id=f"NAV-{role}",
        robot_id="go2-fixture",
        schedule_seed=8006,
        maximum_context_returns=3,
    )

    plan = build_nav_plan(rows)

    assert (plan.blocks, plan.methods, plan.maps) == (blocks, 8, 2)
    assert (plan.calibration_trials, plan.validation_trials, plan.navigation_episodes) == (
        calibration,
        validation,
        episodes,
    )


def test_nav_plan_rejects_duplicate_or_unknown_units() -> None:
    rows = list(
        generate_nav_schedule(
            dataset_role="DEV",
            run_id="NAV-DEV",
            robot_id="go2-fixture",
            schedule_seed=1,
            maximum_context_returns=1,
        )
    )
    rows[1] = replace(rows[1], planned_unit_ids=rows[0].planned_unit_ids)
    with pytest.raises(ValueError, match="duplicate"):
        build_nav_plan(rows)


@pytest.mark.parametrize(
    ("flags", "expected"),
    [
        (NavigationTerminalFlags(True, True, True, True, True), "SAFETY_ABORT"),
        (NavigationTerminalFlags(False, True, True, True, True), "COLLISION"),
        (NavigationTerminalFlags(False, False, True, True, True), "TECH_ABORT"),
        (NavigationTerminalFlags(False, False, False, True, True), "SUCCESS"),
        (NavigationTerminalFlags(timeout=True), "TIMEOUT"),
        (NavigationTerminalFlags(), None),
    ],
)
def test_terminal_priority_is_frozen(flags, expected) -> None:
    assert resolve_navigation_terminal(flags) == expected


@pytest.mark.parametrize("goal", [(0.4, 0.0), (0.0, 0.4)])
def test_fake_two_map_session_integrates_at_50hz_without_posterior_update(
    goal, rich_state_factory
) -> None:
    reset = rich_state_factory(1)
    enroute = replace(
        rich_state_factory(2),
        reference=replace(rich_state_factory(2).reference, pose_se2=(0.0, 0.0, 0.0)),
        causal_reference_body_twist=(0.1, 0.0, 0.0),
    )
    arrived = replace(
        rich_state_factory(3),
        reference=replace(rich_state_factory(3).reference, pose_se2=(*goal, 0.0)),
        causal_reference_body_twist=(0.0, 0.0, 0.0),
    )
    # Waypoint/goal advancement is planner-rate only: samples 1--4 hold the
    # planner state and sample 5 observes arrival at the next 10 Hz tick.
    session = FakeCommandSession([enroute, arrived, arrived, arrived, arrived, arrived])
    controller = controller_config(waypoints=(goal,), goal_radius_m=0.05)
    config = NavigationEpisodeConfig(
        controller=controller,
        timeout_s=1.0,
        collision_footprint_radius_m=0.1,
        obstacles=(),
        posterior_version=0,
    )
    posterior = ["a" * 64]

    execution = execute_navigation_command_session(
        session,
        method_id="B0_raw",
        config=config,
        reset_state=reset,
        first_warmup_deadline_ns=20_000_000,
        first_active_deadline_ns=40_000_000,
        inverse_solver=None,
        posterior_sha256=lambda: posterior[0],
    )

    assert execution.metrics.terminal_reason == "SUCCESS"
    assert execution.metrics.success
    assert execution.metrics.active_samples == 6
    assert session.terminal == ("close", "SUCCESS")
    assert len(session.proposals) == 5
    proposal = session.proposals[0][0]
    assert proposal.metadata["active_sample_index"] == 0
    assert proposal.metadata["controller_cut_monotonic_ns"] == enroute.cut_monotonic_ns
    assert session.deadlines == [40_000_000, 60_000_000, 80_000_000, 100_000_000, 120_000_000]
    assert posterior == ["a" * 64]


def test_collision_preempts_success_and_aborts_without_nonzero_publish(rich_state_factory) -> None:
    reset = rich_state_factory(1)
    collided = replace(
        rich_state_factory(2),
        reference=replace(rich_state_factory(2).reference, pose_se2=(0.4, 0.0, 0.0)),
        health=replace(rich_state_factory(2).health, collision_detected=True),
    )
    session = FakeCommandSession([collided])
    config = NavigationEpisodeConfig(
        controller=controller_config(waypoints=((0.4, 0.0),), goal_radius_m=0.05),
        timeout_s=1.0,
        collision_footprint_radius_m=0.1,
        obstacles=(),
        posterior_version=0,
    )

    execution = execute_navigation_command_session(
        session,
        method_id="B0_raw",
        config=config,
        reset_state=reset,
        first_warmup_deadline_ns=20_000_000,
        first_active_deadline_ns=40_000_000,
        inverse_solver=None,
        posterior_sha256=lambda: "a" * 64,
    )

    assert execution.metrics.terminal_reason == "COLLISION"
    assert not session.proposals
    assert session.terminal == ("abort", "COLLISION", "safety", False)


def test_timeout_is_exact_and_closes_as_valid_failure(rich_state_factory) -> None:
    reset = rich_state_factory(1)
    state = replace(
        rich_state_factory(2),
        causal_reference_body_twist=(0.2, 0.0, 0.0),
    )
    session = FakeCommandSession([state] * 5)
    controller = replace(controller_config(), control_rate_hz=10, planner_rate_hz=10)
    config = NavigationEpisodeConfig(controller, 0.5, 0.1, (), 0)

    execution = execute_navigation_command_session(
        session,
        method_id="B0_raw",
        config=config,
        reset_state=reset,
        first_warmup_deadline_ns=20_000_000,
        first_active_deadline_ns=40_000_000,
        inverse_solver=None,
        posterior_sha256=lambda: "a" * 64,
    )

    assert execution.metrics.terminal_reason == "TIMEOUT"
    assert execution.metrics.completion_time_s == 0.5
    assert execution.metrics.active_samples == 5
    assert session.terminal == ("close", "TIMEOUT")


def test_posterior_mutation_aborts_physical_session_and_raises(rich_state_factory) -> None:
    reset = rich_state_factory(1)
    collided = replace(
        rich_state_factory(2),
        health=replace(rich_state_factory(2).health, collision_detected=True),
    )
    session = FakeCommandSession([collided])
    config = NavigationEpisodeConfig(controller_config(), 1.0, 0.1, (), 0)
    hashes = iter(("a" * 64, "b" * 64))

    with pytest.raises(RuntimeError, match="changed its frozen posterior"):
        execute_navigation_command_session(
            session,
            method_id="B0_raw",
            config=config,
            reset_state=reset,
            first_warmup_deadline_ns=20_000_000,
            first_active_deadline_ns=40_000_000,
            inverse_solver=None,
            posterior_sha256=lambda: next(hashes),
        )

    assert session.terminal[:3] == ("abort", "NAV_POSTERIOR_CHANGED", "internal_fault")
