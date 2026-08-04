from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest

from calibagent.hardware.go2.frames import (
    ReferenceExtrinsic,
    compose_reference_to_base,
    quaternion_matrix_xyzw,
    transform_reference_sample,
    wrap_yaw,
)


@pytest.fixture
def extrinsic() -> ReferenceExtrinsic:
    half = math.pi / 8.0
    return ReferenceExtrinsic(
        parent_frame="reference",
        child_frame="base",
        translation_xyz_m=(1.0, 0.0, 0.2),
        rotation_xyzw=(0.0, 0.0, math.sin(half), math.cos(half)),
    )


@pytest.mark.parametrize(
    ("pose", "expected"),
    [
        ((0.0, 0.0, 0.0), (1.0, 0.0, math.pi / 4.0)),
        ((0.0, 0.0, math.pi / 2.0), (0.0, 1.0, 3.0 * math.pi / 4.0)),
        ((2.0, -1.0, math.pi), (1.0, -1.0, -3.0 * math.pi / 4.0)),
        ((-2.0, 3.0, -math.pi / 2.0), (-2.0, 2.0, -math.pi / 4.0)),
    ],
)
def test_static_forward_left_and_counterclockwise_golden_cases(
    extrinsic: ReferenceExtrinsic,
    pose: tuple[float, float, float],
    expected: tuple[float, float, float],
) -> None:
    assert compose_reference_to_base(pose, extrinsic) == pytest.approx(expected, abs=1e-12)


def test_quaternion_matrix_is_right_handed(extrinsic: ReferenceExtrinsic) -> None:
    matrix = quaternion_matrix_xyzw(extrinsic.rotation_xyzw)
    np.testing.assert_allclose(matrix @ np.asarray([1.0, 0.0, 0.0]), [2**-0.5, 2**-0.5, 0.0])
    assert np.linalg.det(matrix) == pytest.approx(1.0, abs=1e-12)


@pytest.mark.parametrize(
    "quaternion", [(0.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.1), (math.nan, 0.0, 0.0, 1.0)]
)
def test_invalid_quaternions_fail_closed(quaternion: tuple[float, float, float, float]) -> None:
    with pytest.raises(ValueError):
        ReferenceExtrinsic("reference", "base", (0.0, 0.0, 0.0), quaternion)


def test_frame_id_mismatch_is_not_guessed(reference_factory, extrinsic: ReferenceExtrinsic) -> None:
    sample = reference_factory(1, frame_id="map")
    with pytest.raises(ValueError, match="reference frame mismatch"):
        transform_reference_sample(sample, extrinsic, world_frame="world")


def test_child_frame_mismatch_is_not_guessed(
    reference_factory, extrinsic: ReferenceExtrinsic
) -> None:
    sample = reference_factory(1, child_frame_id="onboard_odom")
    with pytest.raises(ValueError, match="child frame mismatch"):
        transform_reference_sample(sample, extrinsic, world_frame="world")


def test_transform_preserves_all_three_clocks(
    reference_factory, extrinsic: ReferenceExtrinsic
) -> None:
    sample = reference_factory(1)
    transformed = transform_reference_sample(sample, extrinsic, world_frame="world")
    assert (
        transformed.source_timestamp_ns,
        transformed.receive_timestamp_ns,
        transformed.monotonic_ns,
    ) == (sample.source_timestamp_ns, sample.receive_timestamp_ns, sample.monotonic_ns)
    assert transformed.child_frame_id == "base"


@pytest.mark.parametrize(
    ("yaw", "wrapped"),
    [(0.0, 0.0), (math.pi, -math.pi), (-math.pi, -math.pi), (3 * math.pi, -math.pi)],
)
def test_yaw_wrapping(yaw: float, wrapped: float) -> None:
    assert wrap_yaw(yaw) == pytest.approx(wrapped)


def test_frame_primitives_reject_each_invalid_shape_and_value(
    reference_factory,
    extrinsic: ReferenceExtrinsic,
) -> None:
    with pytest.raises(ValueError, match="yaw must be finite"):
        wrap_yaw(float("inf"))
    with pytest.raises(ValueError, match="four finite"):
        quaternion_matrix_xyzw((0.0, 0.0, 1.0))  # type: ignore[arg-type]
    for parent, child in (("", "base"), ("reference", ""), ("same", "same")):
        with pytest.raises(ValueError, match="frame"):
            ReferenceExtrinsic(parent, child, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    for translation in ((0.0, 0.0), (0.0, float("nan"), 0.0)):
        with pytest.raises(ValueError, match="translation"):
            ReferenceExtrinsic(
                "reference",
                "base",
                translation,  # type: ignore[arg-type]
                (0.0, 0.0, 0.0, 1.0),
            )
    with pytest.raises(ValueError, match="reference pose"):
        compose_reference_to_base((0.0, float("nan"), 0.0), extrinsic)
    sample = reference_factory(1)
    short_covariance = replace(sample, covariance_se2=(1.0,) * 8)
    with pytest.raises(ValueError, match="row-major"):
        transform_reference_sample(short_covariance, extrinsic, world_frame="world")
    nonfinite_covariance = replace(
        sample,
        covariance_se2=(1.0, 0.0, 0.0, 0.0, float("nan"), 0.0, 0.0, 0.0, 1.0),
    )
    with pytest.raises(ValueError, match="covariance must be finite"):
        transform_reference_sample(nonfinite_covariance, extrinsic, world_frame="world")


def test_quaternion_validation_rejects_computed_matrix_faults(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(np, "allclose", lambda *args, **kwargs: False)
    with pytest.raises(ValueError, match="orthonormal"):
        quaternion_matrix_xyzw((0.0, 0.0, 0.0, 1.0))
    monkeypatch.setattr(np, "allclose", lambda *args, **kwargs: True)
    monkeypatch.setattr(math, "isclose", lambda *args, **kwargs: False)
    with pytest.raises(ValueError, match="determinant"):
        quaternion_matrix_xyzw((0.0, 0.0, 0.0, 1.0))
