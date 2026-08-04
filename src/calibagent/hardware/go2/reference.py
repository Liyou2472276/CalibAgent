"""Causal independent-reference velocity estimation."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from calibagent.hardware.go2.contracts import ReferenceSample


@dataclass(frozen=True)
class CausalVelocityQuality:
    valid: bool
    reason_codes: tuple[str, ...]
    sample_count: int
    horizon_s: float
    rate_hz: float
    maximum_gap_s: float


def _se2_log_twist(
    start_pose: tuple[float, float, float],
    end_pose: tuple[float, float, float],
    elapsed_s: float,
) -> tuple[float, float, float]:
    start = np.asarray(start_pose, dtype=np.float64)
    end = np.asarray(end_pose, dtype=np.float64)
    yaw_values = np.unwrap(np.asarray([start[2], end[2]], dtype=np.float64))
    delta_yaw = float(yaw_values[1] - yaw_values[0])
    displacement = end[:2] - start[:2]
    cosine = math.cos(float(start[2]))
    sine = math.sin(float(start[2]))
    relative_x = cosine * float(displacement[0]) + sine * float(displacement[1])
    relative_y = -sine * float(displacement[0]) + cosine * float(displacement[1])
    if abs(delta_yaw) > 1e-8:
        a = math.sin(delta_yaw) / delta_yaw
        b = (1.0 - math.cos(delta_yaw)) / delta_yaw
    else:
        a = 1.0
        b = 0.0
    denominator = max(a * a + b * b, 1e-15)
    body_x = (a * relative_x + b * relative_y) / denominator
    body_y = (-b * relative_x + a * relative_y) / denominator
    return body_x / elapsed_s, body_y / elapsed_s, delta_yaw / elapsed_s


def estimate_body_twist_causal(
    samples: tuple[ReferenceSample, ...],
    window_s: float,
    *,
    minimum_samples: int = 3,
    maximum_gap_s: float = 0.10,
    minimum_window_ratio: float = 0.5,
) -> tuple[float, float, float, CausalVelocityQuality]:
    """Estimate latest body twist using only present and past source samples."""

    if not math.isfinite(window_s) or window_s <= 0.0:
        raise ValueError("window_s must be finite and positive")
    if minimum_samples < 2:
        raise ValueError("minimum_samples must be at least two")
    reasons: list[str] = []
    if len(samples) < minimum_samples:
        reasons.append("REFERENCE_SAMPLE_COUNT_LOW")
    if not samples:
        quality = CausalVelocityQuality(False, tuple(reasons), 0, 0.0, 0.0, math.inf)
        return 0.0, 0.0, 0.0, quality

    source_times = np.asarray([sample.source_timestamp_ns for sample in samples], dtype=np.int64)
    monotonic_times = np.asarray([sample.monotonic_ns for sample in samples], dtype=np.int64)
    poses = np.asarray([sample.pose_se2 for sample in samples], dtype=np.float64)
    if not np.all(np.isfinite(poses)):
        reasons.append("REFERENCE_INVALID")
    if len(samples) > 1 and (
        np.any(np.diff(source_times) <= 0) or np.any(np.diff(monotonic_times) <= 0)
    ):
        reasons.append("TIMESTAMP_NON_MONOTONIC")
    first_frame = (samples[0].frame_id, samples[0].child_frame_id)
    if any((sample.frame_id, sample.child_frame_id) != first_frame for sample in samples):
        reasons.append("FRAME_MISMATCH")
    if any(sample.tracking_state != "TRACKING" for sample in samples):
        reasons.append("REFERENCE_INVALID")

    cutoff_ns = source_times[-1] - round(window_s * 1_000_000_000)
    selected_indices = np.flatnonzero(source_times >= cutoff_ns)
    start_index = int(selected_indices[0]) if selected_indices.size else len(samples) - 1
    selected_times = source_times[start_index:]
    sample_count = len(selected_times)
    if sample_count < minimum_samples and "REFERENCE_SAMPLE_COUNT_LOW" not in reasons:
        reasons.append("REFERENCE_SAMPLE_COUNT_LOW")
    elapsed_s = (
        float(selected_times[-1] - selected_times[0]) / 1_000_000_000 if sample_count >= 2 else 0.0
    )
    gaps_s = np.diff(selected_times).astype(np.float64) / 1_000_000_000
    maximum_gap = float(np.max(gaps_s)) if len(gaps_s) else math.inf
    if elapsed_s < window_s * minimum_window_ratio:
        reasons.append("MEASUREMENT_WINDOW_UNAVAILABLE")
    if maximum_gap > maximum_gap_s:
        reasons.append("REFERENCE_GAP_EXCEEDED")
    rate_hz = (sample_count - 1) / elapsed_s if elapsed_s > 0.0 else 0.0
    ordered_reasons = tuple(dict.fromkeys(reasons))
    quality = CausalVelocityQuality(
        valid=not ordered_reasons,
        reason_codes=ordered_reasons,
        sample_count=sample_count,
        horizon_s=elapsed_s,
        rate_hz=rate_hz,
        maximum_gap_s=maximum_gap,
    )
    if not quality.valid:
        return 0.0, 0.0, 0.0, quality
    twist = _se2_log_twist(samples[start_index].pose_se2, samples[-1].pose_se2, elapsed_s)
    if not all(math.isfinite(value) for value in twist):
        invalid_quality = CausalVelocityQuality(
            False,
            ("REFERENCE_INVALID",),
            sample_count,
            elapsed_s,
            rate_hz,
            maximum_gap,
        )
        return 0.0, 0.0, 0.0, invalid_quality
    return *twist, quality
