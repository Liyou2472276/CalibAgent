from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np
import pytest

from calibagent.core.navigation import near_obstacle, planner_command, planner_hash, slew_limit

FIXTURE_PATH = Path("tests/fixtures/p7_waypoint_legacy_cases.json")
FIXTURE = json.loads(FIXTURE_PATH.read_text(encoding="utf-8"))


def test_waypoint_oracle_is_bound_to_unmodified_p7_source() -> None:
    assert FIXTURE["schema_version"] == "p7_waypoint_legacy_cases.v1"
    assert FIXTURE["legacy_source_sha256"] == (
        "93b064e5dc348154de6cb07a18a3b3775d2f3deacbfe0e9f6474d7e1572378e4"
    )
    assert FIXTURE["extracted_functions"] == [
        "_planner_command",
        "_slew_limit",
        "_near_obstacle",
        "_planner_hash",
    ]
    assert len(FIXTURE["cases"]) == 20


@pytest.mark.parametrize("case", FIXTURE["cases"], ids=lambda case: str(case["case_id"]))
def test_shared_waypoint_helpers_match_legacy_oracle(case: dict[str, Any]) -> None:
    position = np.asarray(case["position"], dtype=np.float64)
    target = np.asarray(case["target"], dtype=np.float64)
    proposed = np.asarray(case["proposed"], dtype=np.float64)
    previous = np.asarray(case["previous"], dtype=np.float64)
    original_proposed = proposed.copy()
    original_previous = previous.copy()
    expected = case["expected"]
    rtol = float(FIXTURE["rtol"])
    atol = float(FIXTURE["atol"])

    np.testing.assert_allclose(
        planner_command(position, float(case["yaw"]), target, case["navigation"]),
        np.asarray(expected["planner_command"], dtype=np.float64),
        rtol=rtol,
        atol=atol,
    )
    np.testing.assert_allclose(
        slew_limit(proposed, previous, case["navigation"], float(case["control_dt"])),
        np.asarray(expected["slew_limit"], dtype=np.float64),
        rtol=rtol,
        atol=atol,
    )
    assert near_obstacle(
        position,
        case["obstacles"],
        float(case["footprint_radius"]),
    ) is bool(expected["near_obstacle"])
    assert planner_hash(case["planner_payload"]) == expected["planner_hash"]
    np.testing.assert_array_equal(proposed, original_proposed)
    np.testing.assert_array_equal(previous, original_previous)
