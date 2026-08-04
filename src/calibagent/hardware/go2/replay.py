"""Raw P8 measurement replay with deterministic observation verification."""

from __future__ import annotations

import hashlib
import json
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from calibagent.hardware.go2.canonical import canonical_json
from calibagent.interfaces.types import RawTrialData, RobotContext, TrialObservation
from calibagent.measurement.pipeline import MeasurementConfig, MeasurementPipeline


class ReplayIntegrityError(RuntimeError):
    """Raw evidence cannot reproduce its committed scientific observation."""


@dataclass(frozen=True)
class RawTrialRecord:
    timestamps: tuple[float, ...]
    commands: tuple[tuple[float, float, float], ...]
    poses_se2: tuple[tuple[float, float, float], ...]
    terrain_id: str
    payload_kg: float
    battery_ratio: float
    gait_id: str
    session_id: str
    raw_ref: str

    def to_raw(self) -> RawTrialData:
        if not self.raw_ref:
            raise ValueError("raw replay record requires a content reference")
        return RawTrialData(
            timestamps=np.asarray(self.timestamps, dtype=np.float64),
            command=np.asarray(self.commands, dtype=np.float64),
            pose_se2=np.asarray(self.poses_se2, dtype=np.float64),
            context=RobotContext(
                self.terrain_id,
                self.payload_kg,
                self.battery_ratio,
                self.gait_id,
                self.session_id,
            ),
            raw_ref=self.raw_ref,
        )


def _triple(value: object) -> tuple[float, float, float]:
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes)) or len(value) != 3:
        raise ValueError("raw trial vector must have three axes")
    return float(value[0]), float(value[1]), float(value[2])


def observation_preimage(observation: TrialObservation) -> dict[str, object]:
    return {
        "command": {
            "vx": observation.command.vx,
            "vy": observation.command.vy,
            "wz": observation.command.wz,
            "duration_s": observation.command.duration_s,
            "frame": observation.command.frame,
        },
        "mean_velocity": observation.mean_velocity.tolist(),
        "covariance": observation.covariance.tolist(),
        "timestamps": list(observation.timestamps),
        "context": {
            "terrain_id": observation.context.terrain_id,
            "payload_kg": observation.context.payload_kg,
            "battery_ratio": observation.context.battery_ratio,
            "gait_id": observation.context.gait_id,
            "session_id": observation.context.session_id,
        },
        "quality": observation.quality,
        "safety_events": observation.safety_events,
        "raw_ref": observation.raw_ref,
    }


def observation_sha256(observation: TrialObservation) -> str:
    return hashlib.sha256(canonical_json(observation_preimage(observation))).hexdigest()


def replay_raw_trial(
    record: RawTrialRecord,
    *,
    expected_observation_sha256: str,
    measurement_config: MeasurementConfig | None = None,
) -> TrialObservation:
    observation = MeasurementPipeline(measurement_config).process(record.to_raw())
    if observation_sha256(observation) != expected_observation_sha256:
        raise ReplayIntegrityError("raw trial recomputation differs from the committed observation")
    return observation


def load_raw_trial(path: Path) -> RawTrialRecord:
    if path.is_symlink() or not path.is_file():
        raise ReplayIntegrityError("raw trial path is missing or unsafe")
    try:
        value = json.loads(path.read_bytes())
        if not isinstance(value, Mapping):
            raise TypeError
        record = RawTrialRecord(
            timestamps=tuple(float(item) for item in value["timestamps"]),
            commands=tuple(_triple(row) for row in value["commands"]),
            poses_se2=tuple(_triple(row) for row in value["poses_se2"]),
            terrain_id=str(value["terrain_id"]),
            payload_kg=float(value["payload_kg"]),
            battery_ratio=float(value["battery_ratio"]),
            gait_id=str(value["gait_id"]),
            session_id=str(value["session_id"]),
            raw_ref=str(value["raw_ref"]),
        )
    except (KeyError, TypeError, ValueError, json.JSONDecodeError) as error:
        raise ReplayIntegrityError("raw trial file does not match its closed replay schema") from error
    for row in (*record.commands, *record.poses_se2):
        if len(row) != 3:
            raise ReplayIntegrityError("raw trial vector does not have three axes")
    return record
