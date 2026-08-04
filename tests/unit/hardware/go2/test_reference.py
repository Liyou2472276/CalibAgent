from __future__ import annotations

import math

import pytest
from tests.unit.hardware.go2.conftest import se2_constant_twist_pose

from calibagent.hardware.go2.reference import estimate_body_twist_causal


@pytest.mark.parametrize(
    "twist",
    [(0.3, 0.0, 0.0), (0.0, 0.2, 0.0), (0.0, 0.0, 0.4), (0.25, -0.08, 0.35)],
)
def test_causal_se2_log_recovers_constant_body_twist(reference_factory, twist) -> None:
    samples = tuple(
        reference_factory(
            index,
            step_ns=50_000_000,
            pose=se2_constant_twist_pose(index * 0.05, *twist),
        )
        for index in range(11)
    )
    *estimated, quality = estimate_body_twist_causal(samples, 0.4, maximum_gap_s=0.06)
    assert quality.valid
    assert estimated == pytest.approx(twist, abs=1e-12)
    assert quality.sample_count == 9


def test_causal_estimator_does_not_consume_a_future_sample(reference_factory) -> None:
    past = tuple(reference_factory(index, pose=(index * 0.01, 0.0, 0.0)) for index in range(5))
    future = reference_factory(5, pose=(100.0, 100.0, math.pi))
    past_result = estimate_body_twist_causal(past, 0.08)
    with_future_result = estimate_body_twist_causal((*past, future), 0.08)
    assert past_result[:3] != with_future_result[:3]
    assert past_result[:3] == pytest.approx((0.5, 0.0, 0.0), abs=1e-12)


@pytest.mark.parametrize(
    ("mutation", "reason"),
    [
        ("few", "REFERENCE_SAMPLE_COUNT_LOW"),
        ("gap", "REFERENCE_GAP_EXCEEDED"),
        ("frame", "FRAME_MISMATCH"),
        ("tracking", "REFERENCE_INVALID"),
        ("order", "TIMESTAMP_NON_MONOTONIC"),
    ],
)
def test_invalid_reference_windows_return_typed_quality(
    reference_factory, mutation, reason
) -> None:
    samples = [
        reference_factory(index, step_ns=20_000_000, pose=(index * 0.01, 0.0, 0.0))
        for index in range(6)
    ]
    if mutation == "few":
        samples = samples[:2]
    elif mutation == "gap":
        samples[-1] = reference_factory(20, step_ns=20_000_000, pose=(0.2, 0.0, 0.0))
    elif mutation == "frame":
        samples[-1] = reference_factory(5, frame_id="map")
    elif mutation == "tracking":
        samples[-1] = reference_factory(5, tracking_state="LOST")
    elif mutation == "order":
        samples[-1] = reference_factory(4)
    *estimated, quality = estimate_body_twist_causal(tuple(samples), 0.1, maximum_gap_s=0.05)
    assert not quality.valid
    assert reason in quality.reason_codes
    assert estimated == [0.0, 0.0, 0.0]
