from __future__ import annotations

import pytest

from calibagent.hardware.go2.contracts import CommandProposal
from calibagent.interfaces.types import VelocityCommand

from .test_backend import _environment, _prepare_and_arm


def test_session_consumes_snapshot_once_and_separates_scheduler_from_lease_deadline(
    attempt_identity, rich_state_factory
) -> None:
    backend, dependencies, context = _environment(attempt_identity, rich_state_factory)
    prepared, lease = _prepare_and_arm(backend, dependencies, attempt_identity, context)
    session = backend.open_command_session(prepared, context, lease)
    controller = session.snapshot()
    deadline = dependencies["clock"].now_ns() + 20_000_000
    proposal = CommandProposal(
        planned=VelocityCommand(0.1, 0.0, 0.0, 1.0),
        candidate=VelocityCommand(0.1, 0.0, 0.0, 1.0),
        phase="NAVIGATE",
        motion_horizon_s=0.5,
        metadata={},
    )

    receipt = session.publish_tick(
        proposal,
        controller_cut_monotonic_ns=controller.cut_monotonic_ns,
        scheduler_deadline_ns=deadline,
    )

    assert receipt.accepted
    assert dependencies["driver"].lease_deadlines[-1] == min(
        lease.expires_monotonic_ns,
        dependencies["clock"].now_ns() + dependencies["config"].command_lease_ns,
    )
    assert dependencies["driver"].lease_deadlines[-1] != deadline
    with pytest.raises(RuntimeError, match="unconsumed snapshot"):
        session.publish_tick(
            proposal,
            controller_cut_monotonic_ns=controller.cut_monotonic_ns,
            scheduler_deadline_ns=deadline + 20_000_000,
        )


def test_session_rejects_parallel_owner_and_close_is_idempotent(
    attempt_identity, rich_state_factory
) -> None:
    backend, dependencies, context = _environment(attempt_identity, rich_state_factory)
    prepared, lease = _prepare_and_arm(backend, dependencies, attempt_identity, context)
    session = backend.open_command_session(prepared, context, lease)

    with pytest.raises(RuntimeError, match="active command session"):
        backend.open_command_session(prepared, context, lease)

    first = session.close("NAV_SUCCESS")
    second = session.close("NAV_SUCCESS")
    assert first == second
    assert dependencies["recorder"].attempts[0].finalize_count == 1
    with pytest.raises(RuntimeError, match="different terminal"):
        session.close("NAV_TIMEOUT")


def test_session_abort_zeroes_and_finalizes_once(attempt_identity, rich_state_factory) -> None:
    backend, dependencies, context = _environment(attempt_identity, rich_state_factory)
    prepared, lease = _prepare_and_arm(backend, dependencies, attempt_identity, context)
    session = backend.open_command_session(prepared, context, lease)

    physical = session.abort("COLLISION", kind="safety", serious=True)

    assert physical.result.status == "safety_abort"
    assert physical.result.serious_safety_event
    assert dependencies["watchdog"].state == "SAFETY_ABORT_LATCHED"
    assert dependencies["recorder"].attempts[0].finalize_count == 1
    assert session.abort("COLLISION", kind="safety", serious=True) == physical
    with pytest.raises(RuntimeError, match="different terminal"):
        session.abort("WORKSPACE_LIMIT", kind="safety")


def test_session_stabilize_zero_uses_absolute_ticks_and_serious_assessment(
    attempt_identity, rich_state_factory
) -> None:
    backend, dependencies, context = _environment(attempt_identity, rich_state_factory)
    prepared, lease = _prepare_and_arm(backend, dependencies, attempt_identity, context)
    session = backend.open_command_session(prepared, context, lease)
    first = dependencies["clock"].now_ns()

    start_ns, navigate_ns = session.stabilize_zero(duration_s=0.04, first_deadline_ns=first)

    assert start_ns == first
    assert navigate_ns == first + 40_000_000
    assert dependencies["driver"].receipts[-1].logical_command == (0.0, 0.0, 0.0)
    assert not session.assess_online_serious_event("NAV_SUCCESS")
    session.abort("OPERATOR_CANCELLED", kind="operator_cancel")


def test_session_requires_snapshot_and_exact_controller_cut(
    attempt_identity, rich_state_factory
) -> None:
    backend, dependencies, context = _environment(attempt_identity, rich_state_factory)
    prepared, lease = _prepare_and_arm(backend, dependencies, attempt_identity, context)
    session = backend.open_command_session(prepared, context, lease)
    command = VelocityCommand(0.0, 0.0, 0.0, 1.0)
    proposal = CommandProposal(command, command, "NAVIGATE", 0.0, {})

    with pytest.raises(RuntimeError, match="unconsumed snapshot"):
        session.publish_tick(
            proposal,
            controller_cut_monotonic_ns=dependencies["clock"].now_ns(),
            scheduler_deadline_ns=dependencies["clock"].now_ns(),
        )
    controller = session.snapshot()
    with pytest.raises(RuntimeError, match="controller cut differs"):
        session.publish_tick(
            proposal,
            controller_cut_monotonic_ns=controller.cut_monotonic_ns + 1,
            scheduler_deadline_ns=dependencies["clock"].now_ns(),
        )
    session.abort("OPERATOR_CANCELLED", kind="operator_cancel")


def test_open_failure_after_arm_terminalizes_inside_backend(
    attempt_identity, rich_state_factory
) -> None:
    backend, dependencies, context = _environment(attempt_identity, rich_state_factory)
    prepared, lease = _prepare_and_arm(backend, dependencies, attempt_identity, context)
    dependencies["watchdog"].fail_begin_error = RuntimeError("begin failed")

    with pytest.raises(RuntimeError, match="begin failed") as caught:
        backend.open_command_session(prepared, context, lease)

    assert caught.value.physical_commit.result.terminal_reason == "UNCLASSIFIED_INTERNAL_FAULT"
    assert dependencies["watchdog"].state == "TECH_ABORT_DISARMED"
    assert dependencies["recorder"].attempts[0].finalize_count == 1
