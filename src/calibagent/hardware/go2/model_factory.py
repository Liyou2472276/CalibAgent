"""Leakage-safe P8 model construction and atomic posterior snapshots."""

from __future__ import annotations

import hashlib
import math
import os
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import numpy as np

from calibagent.core.models.bayesian import BayesianBasisModel
from calibagent.core.models.features import BasisTransformer
from calibagent.hardware.go2.canonical import canonical_json, semantic_sha256
from calibagent.hardware.go2.config import load_command_table
from calibagent.interfaces.types import PriorState


@dataclass(frozen=True)
class P8ModelFactoryConfig:
    protocol: Literal["NAV", "SHIFT"]
    feature_set: Literal["m1_affine", "m2_affine_cross_hinge"]
    feature_reference_path: Path
    feature_reference_sha256: str
    command_lower: tuple[float, float, float]
    command_upper: tuple[float, float, float]
    maximum_linear_norm: float
    hinge_thresholds: tuple[float, float, float]
    maximum_basis_condition_number: float
    prior_gain: tuple[float, float, float]
    prior_scale: float
    noise_variance_vx_vy_wz: tuple[float, float, float]

    def __post_init__(self) -> None:
        expected = "m1_affine" if self.protocol == "NAV" else "m2_affine_cross_hinge"
        if self.feature_set != expected:
            raise ValueError(f"{self.protocol} requires frozen feature set {expected}")
        finite_vectors = (
            self.command_lower,
            self.command_upper,
            self.hinge_thresholds,
            self.prior_gain,
            self.noise_variance_vx_vy_wz,
        )
        if any(len(values) != 3 or not all(math.isfinite(value) for value in values) for values in finite_vectors):
            raise ValueError("model factory vectors must contain three finite values")
        if any(low >= high for low, high in zip(self.command_lower, self.command_upper, strict=True)):
            raise ValueError("model command lower bounds must be below upper bounds")
        if any(value <= 0.0 for value in self.prior_gain + self.noise_variance_vx_vy_wz):
            raise ValueError("prior gains and noise variances must be positive")
        positive = (
            self.maximum_linear_norm,
            self.maximum_basis_condition_number,
            self.prior_scale,
        )
        if not all(math.isfinite(value) and value > 0.0 for value in positive):
            raise ValueError("model norm, condition limit, and prior scale must be positive")
        if self.feature_set == "m2_affine_cross_hinge" and any(
            threshold < low or threshold > high
            for threshold, low, high in zip(
                self.hinge_thresholds, self.command_lower, self.command_upper, strict=True
            )
        ):
            raise ValueError("hinge thresholds must lie inside the frozen command bounds")


@dataclass(frozen=True)
class P8ModelBundle:
    model: BayesianBasisModel
    transformer_sha256: str
    reference_commands_sha256: str
    basis_rank: int
    basis_condition_number: float


class P8ModelFactory:
    def __init__(self, config: P8ModelFactoryConfig) -> None:
        self.config = config

    def create(self) -> P8ModelBundle:
        rows = load_command_table(
            self.config.feature_reference_path,
            self.config.feature_reference_sha256,
            lower_vx_vy_wz=self.config.command_lower,
            upper_vx_vy_wz=self.config.command_upper,
            maximum_linear_norm=self.config.maximum_linear_norm,
        )
        reference = np.asarray([row.command for row in rows], dtype=np.float64)
        transformer = BasisTransformer(
            self.config.feature_set, self.config.hinge_thresholds
        ).fit(reference)
        basis = transformer.transform(reference)
        rank = int(np.linalg.matrix_rank(basis))
        if rank != basis.shape[1]:
            raise ValueError("feature reference basis is not full column rank")
        condition = float(np.linalg.cond(basis, p=2))
        if not math.isfinite(condition) or condition > self.config.maximum_basis_condition_number:
            raise ValueError("feature reference basis exceeds its frozen condition limit")
        targets = reference * np.asarray(self.config.prior_gain, dtype=np.float64)[None, :]
        coefficients = np.linalg.lstsq(basis, targets, rcond=None)[0]
        prior_mean = coefficients.T
        model_id = f"basis_blr/{self.config.feature_set}"
        model = BayesianBasisModel(
            transformer,
            prior_scale=self.config.prior_scale,
            noise_variance=self.config.noise_variance_vx_vy_wz,
            model_id=model_id,
        )
        model.initialize(PriorState(mean=prior_mean))
        return P8ModelBundle(
            model=model,
            transformer_sha256=semantic_sha256(transformer.to_dict()),
            reference_commands_sha256=semantic_sha256(reference.tolist()),
            basis_rank=rank,
            basis_condition_number=condition,
        )


@dataclass(frozen=True)
class PosteriorSnapshotRef:
    relative_path: str
    raw_sha256: str
    size_bytes: int
    posterior_version: int
    model_id: str
    transformer_sha256: str


class PosteriorSnapshotStore:
    """Atomic, content-addressed NPZ snapshots with a separately atomic live pointer."""

    def __init__(self, root: Path) -> None:
        self.root = root
        self.snapshots = root / "posterior_snapshots"
        self.snapshots.mkdir(parents=True, exist_ok=True)
        if self.root.is_symlink() or self.snapshots.is_symlink():
            raise ValueError("posterior store directories cannot be symlinks")

    @staticmethod
    def _raw_sha256(path: Path) -> str:
        return hashlib.sha256(path.read_bytes()).hexdigest()

    def save(self, bundle: P8ModelBundle) -> PosteriorSnapshotRef:
        descriptor, temporary_name = tempfile.mkstemp(prefix=".posterior.", suffix=".npz", dir=self.snapshots)
        os.close(descriptor)
        temporary = Path(temporary_name)
        try:
            bundle.model.save_state(temporary)
            with temporary.open("rb") as stream:
                os.fsync(stream.fileno())
            digest = self._raw_sha256(temporary)
            name = f"posterior_v{bundle.model.posterior_version:04d}_{digest}.npz"
            destination = self.snapshots / name
            if destination.exists():
                if destination.read_bytes() != temporary.read_bytes():
                    raise RuntimeError("posterior content-address collision")
            else:
                os.replace(temporary, destination)
                directory_fd = os.open(self.snapshots, os.O_RDONLY)
                try:
                    os.fsync(directory_fd)
                finally:
                    os.close(directory_fd)
            reference = PosteriorSnapshotRef(
                relative_path=destination.relative_to(self.root).as_posix(),
                raw_sha256=digest,
                size_bytes=destination.stat().st_size,
                posterior_version=bundle.model.posterior_version,
                model_id=bundle.model.model_id,
                transformer_sha256=bundle.transformer_sha256,
            )
            self._install_current(reference)
            return reference
        finally:
            if temporary.exists():
                temporary.unlink()

    def _install_current(self, reference: PosteriorSnapshotRef) -> None:
        raw = canonical_json(reference)
        descriptor, temporary_name = tempfile.mkstemp(prefix=".current.", dir=self.root)
        temporary = Path(temporary_name)
        try:
            with os.fdopen(descriptor, "wb") as stream:
                stream.write(raw)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.root / "posterior_current.json")
            directory_fd = os.open(self.root, os.O_RDONLY)
            try:
                os.fsync(directory_fd)
            finally:
                os.close(directory_fd)
        finally:
            if temporary.exists():
                temporary.unlink()

    def load(self, reference: PosteriorSnapshotRef) -> BayesianBasisModel:
        path = self.root / reference.relative_path
        if path.is_symlink() or not path.is_file():
            raise RuntimeError("posterior snapshot path is missing or a symlink")
        raw = path.read_bytes()
        if len(raw) != reference.size_bytes or hashlib.sha256(raw).hexdigest() != reference.raw_sha256:
            raise RuntimeError("posterior snapshot size or hash mismatch")
        model = BayesianBasisModel.load_state(path)
        if model.posterior_version != reference.posterior_version or model.model_id != reference.model_id:
            raise RuntimeError("posterior snapshot identity differs from its reference")
        if semantic_sha256(model.transformer.to_dict()) != reference.transformer_sha256:
            raise RuntimeError("posterior transformer hash differs from its reference")
        return model
