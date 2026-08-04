"""Generate the P7 waypoint parity oracle without importing Isaac Lab.

This generator is intentionally pinned to the last P7 runner revision that
owned the four pure waypoint helpers. It extracts only those AST function
nodes, executes deterministic cases, and refuses to bless a different source.
"""

from __future__ import annotations

import argparse
import ast
import hashlib
import json
from pathlib import Path
from typing import Any

import numpy as np

LEGACY_SOURCE_SHA256 = "93b064e5dc348154de6cb07a18a3b3775d2f3deacbfe0e9f6474d7e1572378e4"
FUNCTION_NAMES = (
    "_planner_command",
    "_slew_limit",
    "_near_obstacle",
    "_planner_hash",
)


def _sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _load_legacy_functions(source_path: Path) -> tuple[dict[str, Any], str]:
    source = source_path.read_bytes()
    source_sha256 = _sha256(source)
    if source_sha256 != LEGACY_SOURCE_SHA256:
        raise RuntimeError(
            "legacy P7 runner hash changed before oracle generation: "
            f"expected {LEGACY_SOURCE_SHA256}, got {source_sha256}"
        )
    tree = ast.parse(source, filename=str(source_path))
    nodes: list[ast.stmt] = [
        node
        for node in tree.body
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
        and node.name in FUNCTION_NAMES
    ]
    found = {
        node.name
        for node in nodes
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
    }
    if found != set(FUNCTION_NAMES):
        raise RuntimeError(f"legacy helper extraction mismatch: {sorted(found)}")
    nodes.sort(
        key=lambda node: FUNCTION_NAMES.index(node.name)
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
        else len(FUNCTION_NAMES)
    )
    extracted = ast.Module(body=nodes, type_ignores=[])
    ast.fix_missing_locations(extracted)
    namespace: dict[str, Any] = {
        "np": np,
        "json": json,
        "hashlib": hashlib,
        "Any": Any,
    }
    exec(compile(extracted, str(source_path), "exec"), namespace)
    source_text = source.decode("utf-8")
    segments = [ast.get_source_segment(source_text, node) or "" for node in nodes]
    return namespace, _sha256("\n\n".join(segments).encode("utf-8"))


def _case(index: int) -> dict[str, Any]:
    sign = -1.0 if index % 2 else 1.0
    position = np.asarray([0.17 * index - 1.3, sign * (0.11 * index + 0.05)])
    if index == 0:
        target = position.copy()
    else:
        target = position + np.asarray(
            [sign * (0.19 + 0.03 * index), -sign * (0.07 + 0.025 * index)]
        )
    navigation = {
        "cruise_speed_mps": 0.18 + 0.002 * (index % 3),
        "position_gain": 0.55 + 0.01 * (index % 4),
        "maximum_lateral_speed_mps": 0.14,
        "heading_gain": 0.75 + 0.02 * (index % 5),
        "maximum_yaw_rate_rps": 0.25,
        "maximum_linear_accel_mps2": 0.60 + 0.03 * (index % 3),
        "maximum_angular_accel_rps2": 1.20 + 0.05 * (index % 4),
    }
    proposed = np.asarray(
        [sign * (0.03 * index - 0.16), -sign * (0.015 * index + 0.02), 0.04 * index - 0.31]
    )
    previous = np.asarray(
        [-sign * (0.01 * index + 0.01), sign * (0.008 * index), 0.17 - 0.02 * index]
    )
    footprint_radius = 0.16 + 0.005 * (index % 3)
    obstacles = [
        {
            "center": [0.12 * index - 0.7, -0.09 * index + 0.4, 0.25],
            "size": [0.45 + 0.01 * (index % 2), 0.32, 0.5],
        },
        {
            "center": [2.0 - 0.03 * index, -1.5 + 0.02 * index, 0.3],
            "size": [0.25, 0.55, 0.6],
        },
    ]
    payload = {
        "navigation": navigation,
        "waypoints": [
            [float(position[0]), float(position[1])],
            [float(target[0]), float(target[1])],
        ],
        "obstacles": obstacles,
        "ignored_runtime_value": index,
    }
    return {
        "case_id": f"case_{index:02d}",
        "position": position.tolist(),
        "yaw": -2.4 + 0.27 * index,
        "target": target.tolist(),
        "navigation": navigation,
        "proposed": proposed.tolist(),
        "previous": previous.tolist(),
        "control_dt": 0.02 * (1 + index % 5),
        "obstacles": obstacles,
        "footprint_radius": footprint_radius,
        "planner_payload": payload,
    }


def generate(source_path: Path, output_path: Path) -> None:
    namespace, extracted_sha256 = _load_legacy_functions(source_path)
    planner_command = namespace["_planner_command"]
    slew_limit = namespace["_slew_limit"]
    near_obstacle = namespace["_near_obstacle"]
    planner_hash = namespace["_planner_hash"]
    cases = []
    for index in range(20):
        item = _case(index)
        expected = {
            "planner_command": planner_command(
                np.asarray(item["position"], dtype=np.float64),
                float(item["yaw"]),
                np.asarray(item["target"], dtype=np.float64),
                item["navigation"],
            ).tolist(),
            "slew_limit": slew_limit(
                np.asarray(item["proposed"], dtype=np.float64),
                np.asarray(item["previous"], dtype=np.float64),
                item["navigation"],
                float(item["control_dt"]),
            ).tolist(),
            "near_obstacle": near_obstacle(
                np.asarray(item["position"], dtype=np.float64),
                item["obstacles"],
                float(item["footprint_radius"]),
            ),
            "planner_hash": planner_hash(item["planner_payload"]),
        }
        cases.append({**item, "expected": expected})
    fixture = {
        "schema_version": "p7_waypoint_legacy_cases.v1",
        "legacy_source_path": source_path.as_posix(),
        "legacy_source_sha256": LEGACY_SOURCE_SHA256,
        "extracted_functions": list(FUNCTION_NAMES),
        "extracted_source_sha256": extracted_sha256,
        "rtol": 1e-12,
        "atol": 1e-12,
        "cases": cases,
    }
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(
        json.dumps(fixture, indent=2, sort_keys=True, allow_nan=False) + "\n",
        encoding="utf-8",
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--source",
        type=Path,
        default=Path("sim/isaaclab/calibagent_sim/p7_runner.py"),
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("tests/fixtures/p7_waypoint_legacy_cases.json"),
    )
    args = parser.parse_args()
    generate(args.source, args.output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
