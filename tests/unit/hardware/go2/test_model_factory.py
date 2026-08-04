from __future__ import annotations

from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from calibagent.hardware.go2.config import raw_file_sha256
from calibagent.hardware.go2.model_factory import (
    P8ModelFactory,
    P8ModelFactoryConfig,
    PosteriorSnapshotStore,
)

REPOSITORY_ROOT = Path(__file__).resolve().parents[4]
COMMANDS = REPOSITORY_ROOT / "configs/commands"


def model_config(protocol: str = "NAV") -> P8ModelFactoryConfig:
    feature_set = "m1_affine" if protocol == "NAV" else "m2_affine_cross_hinge"
    path = COMMANDS / protocol.lower() / "feature_reference_pool.csv"
    return P8ModelFactoryConfig(
        protocol=protocol,
        feature_set=feature_set,
        feature_reference_path=path,
        feature_reference_sha256=raw_file_sha256(path),
        command_lower=(-0.3, -0.15, -0.3),
        command_upper=(0.3, 0.15, 0.3),
        maximum_linear_norm=0.5,
        hinge_thresholds=(0.15, 0.1, 0.25),
        maximum_basis_condition_number=1e8,
        prior_gain=(1.0, 1.0, 1.0),
        prior_scale=1.5,
        noise_variance_vx_vy_wz=(0.01, 0.01, 0.02),
    )


@pytest.mark.parametrize(
    ("protocol", "model_id", "features"),
    [
        ("NAV", "basis_blr/m1_affine", 4),
        ("SHIFT", "basis_blr/m2_affine_cross_hinge", 13),
    ],
)
def test_model_factory_builds_full_rank_identity_prior(protocol, model_id, features) -> None:
    bundle = P8ModelFactory(model_config(protocol)).create()
    commands = np.asarray([[0.2, -0.1, 0.25], [-0.2, 0.1, -0.25]])
    prediction, _ = bundle.model.predict_batch(commands, include_noise=False)

    assert bundle.model.model_id == model_id
    assert bundle.model.posterior_version == 0
    assert bundle.basis_rank == features
    assert bundle.basis_condition_number <= 1e8
    np.testing.assert_allclose(prediction, commands, atol=1e-12)


def test_factory_returns_deeply_independent_posterior_objects() -> None:
    factory = P8ModelFactory(model_config())
    left = factory.create()
    right = factory.create()
    right_before = right.model.posterior_covariances

    left.model.update_batch(np.asarray([[0.1, 0.0, 0.0]]), np.asarray([[0.08, 0.0, 0.0]]))

    assert left.model is not right.model
    assert left.model.transformer is not right.model.transformer
    assert left.model.posterior_version == 1
    assert right.model.posterior_version == 0
    np.testing.assert_array_equal(right.model.posterior_covariances, right_before)


@pytest.mark.parametrize(
    "mutator",
    [
        lambda config: replace(config, feature_set="m2_affine_cross_hinge"),
        lambda config: replace(config, prior_gain=(1.0, 0.0, 1.0)),
        lambda config: replace(config, prior_scale=0.0),
        lambda config: replace(config, hinge_thresholds=(9.0, 0.1, 0.25), protocol="SHIFT"),
    ],
)
def test_model_factory_config_fails_closed(mutator) -> None:
    with pytest.raises(ValueError):
        mutator(model_config())


def test_model_factory_rejects_nonfinite_vectors_and_invalid_bounds() -> None:
    with pytest.raises(ValueError, match="finite"):
        replace(model_config(), prior_gain=(1.0, np.nan, 1.0))
    with pytest.raises(ValueError, match="lower bounds"):
        replace(model_config(), command_lower=(0.3, -0.15, -0.3))


def test_model_factory_rejects_rank_or_condition_gate(monkeypatch) -> None:
    factory = P8ModelFactory(model_config())
    monkeypatch.setattr("calibagent.hardware.go2.model_factory.np.linalg.matrix_rank", lambda value: 0)
    with pytest.raises(ValueError, match="full column rank"):
        factory.create()
    monkeypatch.undo()
    with pytest.raises(ValueError, match="condition"):
        P8ModelFactory(replace(model_config(), maximum_basis_condition_number=1.0)).create()


def test_atomic_posterior_snapshot_round_trip_preserves_p8_identity(tmp_path) -> None:
    bundle = P8ModelFactory(model_config()).create()
    store = PosteriorSnapshotStore(tmp_path)

    first = store.save(bundle)
    second = store.save(bundle)
    restored = store.load(first)

    assert first == second
    assert first.relative_path.startswith("posterior_snapshots/posterior_v0000_")
    assert restored.model_id == "basis_blr/m1_affine"
    assert restored.posterior_version == 0
    np.testing.assert_array_equal(restored.posterior_means, bundle.model.posterior_means)
    assert (tmp_path / "posterior_current.json").is_file()


def test_posterior_snapshot_detects_tampering(tmp_path) -> None:
    bundle = P8ModelFactory(model_config()).create()
    store = PosteriorSnapshotStore(tmp_path)
    reference = store.save(bundle)
    path = tmp_path / reference.relative_path
    path.write_bytes(path.read_bytes() + b"tamper")

    with pytest.raises(RuntimeError, match="size or hash"):
        store.load(reference)


def test_posterior_snapshot_rejects_missing_or_mismatched_identity(tmp_path) -> None:
    bundle = P8ModelFactory(model_config()).create()
    store = PosteriorSnapshotStore(tmp_path)
    reference = store.save(bundle)

    with pytest.raises(RuntimeError, match="identity"):
        store.load(replace(reference, model_id="wrong"))
    with pytest.raises(RuntimeError, match="transformer"):
        store.load(replace(reference, transformer_sha256="0" * 64))
    with pytest.raises(RuntimeError, match="missing"):
        store.load(replace(reference, relative_path="posterior_snapshots/missing.npz"))
