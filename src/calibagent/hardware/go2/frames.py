"""Frozen reference-to-base transform validation and SE(2) composition."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from calibagent.hardware.go2.contracts import ReferenceSample


def wrap_yaw(yaw: float) -> float:
    """Wrap a finite yaw to [-pi, pi)."""

    if not math.isfinite(yaw):
        raise ValueError("yaw must be finite")
    return (yaw + math.pi) % (2.0 * math.pi) - math.pi


def quaternion_matrix_xyzw(rotation_xyzw: tuple[float, float, float, float]) -> NDArray[np.float64]:
    """Return a validated 3x3 active rotation matrix for an xyzw quaternion."""

    quaternion = np.asarray(rotation_xyzw, dtype=np.float64)
    if quaternion.shape != (4,) or not np.all(np.isfinite(quaternion)):
        raise ValueError("rotation_xyzw must contain four finite values")
    norm = float(np.linalg.norm(quaternion))
    if abs(norm - 1.0) > 1e-6:
        raise ValueError("rotation quaternion norm must be within 1e-6 of one")
    x, y, z, w = quaternion / norm
    matrix = np.asarray(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )
    if not np.allclose(matrix.T @ matrix, np.eye(3), rtol=0.0, atol=1e-12):
        raise ValueError("rotation matrix is not orthonormal")
    if not math.isclose(float(np.linalg.det(matrix)), 1.0, rel_tol=0.0, abs_tol=1e-12):
        raise ValueError("rotation matrix determinant must equal one")
    return matrix


@dataclass(frozen=True)
class ReferenceExtrinsic:
    parent_frame: str
    child_frame: str
    translation_xyz_m: tuple[float, float, float]
    rotation_xyzw: tuple[float, float, float, float]

    def __post_init__(self) -> None:
        if not self.parent_frame or not self.child_frame:
            raise ValueError("extrinsic frame IDs cannot be empty")
        if self.parent_frame == self.child_frame:
            raise ValueError("extrinsic parent and child frames must differ")
        translation = np.asarray(self.translation_xyz_m, dtype=np.float64)
        if translation.shape != (3,) or not np.all(np.isfinite(translation)):
            raise ValueError("translation_xyz_m must contain three finite values")
        quaternion_matrix_xyzw(self.rotation_xyzw)

    @property
    def yaw_rad(self) -> float:
        matrix = quaternion_matrix_xyzw(self.rotation_xyzw)
        return math.atan2(float(matrix[1, 0]), float(matrix[0, 0]))


def compose_reference_to_base(
    pose_world_reference: tuple[float, float, float], extrinsic: ReferenceExtrinsic
) -> tuple[float, float, float]:
    """Compute T_world_base = T_world_reference * T_reference_base."""

    x_reference, y_reference, yaw_reference = pose_world_reference
    if not all(math.isfinite(value) for value in pose_world_reference):
        raise ValueError("reference pose must be finite")
    tx, ty, _ = extrinsic.translation_xyz_m
    cosine = math.cos(yaw_reference)
    sine = math.sin(yaw_reference)
    return (
        x_reference + cosine * tx - sine * ty,
        y_reference + sine * tx + cosine * ty,
        wrap_yaw(yaw_reference + extrinsic.yaw_rad),
    )


def transform_reference_sample(
    sample: ReferenceSample,
    extrinsic: ReferenceExtrinsic,
    *,
    world_frame: str,
) -> ReferenceSample:
    """Transform one independent reference pose while preserving raw clocks."""

    if sample.frame_id != world_frame:
        raise ValueError(
            f"reference frame mismatch: expected {world_frame!r}, got {sample.frame_id!r}"
        )
    if sample.child_frame_id != extrinsic.parent_frame:
        raise ValueError(
            "reference child frame mismatch: "
            f"expected {extrinsic.parent_frame!r}, got {sample.child_frame_id!r}"
        )
    if len(sample.covariance_se2) != 9:
        raise ValueError("reference covariance must be a row-major 3x3 matrix")
    covariance = np.asarray(sample.covariance_se2, dtype=np.float64).reshape(3, 3)
    if not np.all(np.isfinite(covariance)):
        raise ValueError("reference covariance must be finite")
    yaw = sample.pose_se2[2]
    rotation = np.asarray(
        [[math.cos(yaw), -math.sin(yaw), 0.0], [math.sin(yaw), math.cos(yaw), 0.0], [0, 0, 1]],
        dtype=np.float64,
    )
    transformed_covariance = rotation @ covariance @ rotation.T
    return ReferenceSample(
        source_timestamp_ns=sample.source_timestamp_ns,
        receive_timestamp_ns=sample.receive_timestamp_ns,
        monotonic_ns=sample.monotonic_ns,
        frame_id=sample.frame_id,
        child_frame_id=extrinsic.child_frame,
        pose_se2=compose_reference_to_base(sample.pose_se2, extrinsic),
        covariance_se2=tuple(float(value) for value in transformed_covariance.ravel()),
        tracking_state=sample.tracking_state,
    )
