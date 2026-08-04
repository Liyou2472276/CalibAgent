"""Pure waypoint helpers extracted byte-for-byte in behavior from P7."""

from __future__ import annotations

import hashlib
import json
from typing import Any

import numpy as np
from numpy.typing import NDArray

FloatArray = NDArray[np.float64]


def planner_command(
    position: FloatArray,
    yaw: float,
    target: FloatArray,
    navigation: dict[str, Any],
) -> FloatArray:
    delta = target - position
    cosine, sine = np.cos(yaw), np.sin(yaw)
    body = np.asarray(
        [
            cosine * delta[0] + sine * delta[1],
            -sine * delta[0] + cosine * delta[1],
        ],
        dtype=np.float64,
    )
    distance = float(np.linalg.norm(body))
    if distance <= 1e-12:
        return np.zeros(3, dtype=np.float64)
    speed = min(
        float(navigation["cruise_speed_mps"]),
        float(navigation["position_gain"]) * distance,
    )
    direction = body / distance
    heading_error = float(np.arctan2(body[1], body[0]))
    return np.asarray(
        [
            speed * direction[0],
            float(
                np.clip(
                    speed * direction[1],
                    -float(navigation["maximum_lateral_speed_mps"]),
                    float(navigation["maximum_lateral_speed_mps"]),
                )
            ),
            float(
                np.clip(
                    float(navigation["heading_gain"]) * heading_error,
                    -float(navigation["maximum_yaw_rate_rps"]),
                    float(navigation["maximum_yaw_rate_rps"]),
                )
            ),
        ],
        dtype=np.float64,
    )


def slew_limit(
    proposed: FloatArray,
    previous: FloatArray,
    navigation: dict[str, Any],
    control_dt: float,
) -> FloatArray:
    output = proposed.copy()
    delta = output[:2] - previous[:2]
    limit = float(navigation["maximum_linear_accel_mps2"]) * control_dt
    norm = float(np.linalg.norm(delta))
    if norm > limit:
        output[:2] = previous[:2] + delta * (limit / norm)
    angular_limit = float(navigation["maximum_angular_accel_rps2"]) * control_dt
    output[2] = previous[2] + float(
        np.clip(output[2] - previous[2], -angular_limit, angular_limit)
    )
    return output


def near_obstacle(
    position: FloatArray,
    obstacles: list[dict[str, Any]],
    footprint_radius: float,
) -> bool:
    for obstacle in obstacles:
        center = np.asarray(obstacle["center"], dtype=np.float64)
        size = np.asarray(obstacle["size"], dtype=np.float64)
        if (
            abs(float(position[0] - center[0])) <= size[0] / 2.0 + footprint_radius
            and abs(float(position[1] - center[1])) <= size[1] / 2.0 + footprint_radius
        ):
            return True
    return False


def planner_hash(payload: dict[str, Any]) -> str:
    frozen = {
        "navigation": payload["navigation"],
        "waypoints": payload["waypoints"],
        "obstacles": payload["obstacles"],
    }
    encoded = json.dumps(frozen, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(encoded).hexdigest()
