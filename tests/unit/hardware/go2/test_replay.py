from __future__ import annotations

import numpy as np
import pytest

from calibagent.hardware.go2.replay import (
    RawTrialRecord,
    ReplayIntegrityError,
    observation_sha256,
    replay_raw_trial,
)
from calibagent.measurement.pipeline import MeasurementConfig, MeasurementPipeline


def raw_record() -> RawTrialRecord:
    timestamps = tuple(np.linspace(0.0, 2.0, 101))
    poses = tuple((0.2 * t, -0.05 * t, 0.1 * t) for t in timestamps)
    commands = tuple((0.2, -0.05, 0.1) for _ in timestamps)
    return RawTrialRecord(
        timestamps,
        commands,
        poses,
        "fixture_floor",
        0.0,
        0.9,
        "fixture_gait",
        "fixture_session",
        "raw/trial.json",
    )


def test_raw_replay_reconstructs_identical_observation_hash() -> None:
    config = MeasurementConfig(min_samples=30, min_steady_ratio=0.0)
    expected = MeasurementPipeline(config).process(raw_record().to_raw())

    replayed = replay_raw_trial(
        raw_record(),
        expected_observation_sha256=observation_sha256(expected),
        measurement_config=config,
    )

    assert observation_sha256(replayed) == observation_sha256(expected)
    assert replayed.valid


def test_raw_replay_fails_closed_on_hash_mismatch() -> None:
    with pytest.raises(ReplayIntegrityError, match="differs"):
        replay_raw_trial(raw_record(), expected_observation_sha256="0" * 64)
