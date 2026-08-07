"""Strict single-source contract for P8 robot dependencies."""

from __future__ import annotations

import hashlib
import os
import re
from pathlib import Path, PurePosixPath
from typing import Any

import yaml

from calibagent.hardware.go2.canonical import semantic_sha256

SENTINEL = "UNSET-P8-NOT-INTEGRATED"
DEPENDENCY_IDS = ("UNITREE_SDK", "COMMAND_BRIDGE", "REFERENCE_STACK")
TOP_LEVEL_FIELDS = {"schema_version", "dependencies", "manifest_sha256"}
DEPENDENCY_FIELDS = {
    "dependency_id",
    "repository_url",
    "commit_sha40",
    "license_spdx",
    "license_evidence_source_path",
    "license_evidence_release_path",
    "license_evidence_raw_sha256",
    "patch_status",
    "patch_source_path",
    "patch_release_path",
    "patch_raw_sha256",
}
SHA256 = re.compile(r"^[0-9a-f]{64}$")
COMMIT = re.compile(r"^[0-9a-f]{40}$")
REPOSITORY_URL = re.compile(r"^(?:https|ssh)://\S+$")


class RobotDependencyError(ValueError):
    """A dependency pin, evidence file, or exact allowlist is invalid."""


class _UniqueKeyLoader(yaml.SafeLoader):
    pass


def _construct_mapping(
    loader: _UniqueKeyLoader, node: yaml.MappingNode, deep: bool = False
) -> dict[Any, Any]:
    result: dict[Any, Any] = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node, deep=deep)
        if key in result:
            raise RobotDependencyError(f"duplicate YAML key: {key!r}")
        result[key] = loader.construct_object(value_node, deep=deep)
    return result


_UniqueKeyLoader.add_constructor(
    yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _construct_mapping
)


def _strict_file(root: Path, relative: str) -> Path:
    pure = PurePosixPath(relative)
    if (
        not relative
        or relative.startswith("/")
        or "\\" in relative
        or any(part in {"", ".", ".."} for part in pure.parts)
        or pure.as_posix() != relative
    ):
        raise RobotDependencyError(f"non-canonical dependency path: {relative!r}")
    candidate = root.joinpath(*pure.parts)
    if candidate.is_symlink():
        raise RobotDependencyError(f"dependency input is a symlink: {relative}")
    try:
        resolved = candidate.resolve(strict=True)
    except OSError as error:
        raise RobotDependencyError(f"missing dependency input: {relative}") from error
    if resolved != candidate or not resolved.is_file() or not resolved.is_relative_to(root):
        raise RobotDependencyError(f"unsafe dependency input: {relative}")
    return resolved


def _raw_sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _load_manifest(path: Path) -> dict[str, Any]:
    try:
        value = yaml.load(path.read_text(encoding="utf-8"), Loader=_UniqueKeyLoader)
    except (OSError, UnicodeError, yaml.YAMLError) as error:
        raise RobotDependencyError(f"cannot read dependency manifest: {error}") from error
    if not isinstance(value, dict) or not all(isinstance(key, str) for key in value):
        raise RobotDependencyError("dependency manifest must be a string-keyed object")
    return value


def validate_robot_dependencies(
    repository_root: Path, *, allow_unset: bool
) -> dict[str, Any]:
    """Validate the exact manifest/evidence tree and optionally allow tracked sentinels."""

    root = repository_root.resolve(strict=True)
    if not root.is_dir() or repository_root.is_symlink():
        raise RobotDependencyError("repository root is not a real directory")
    for relative in (
        "env/robot/Dockerfile",
        "env/robot/requirements.lock.txt",
        "env/robot/rosdep.lock-or-install-manifest.txt",
    ):
        _strict_file(root, relative)
    if os.path.lexists(root / "env/unitree_sdk_commit.txt"):
        raise RobotDependencyError("obsolete secondary Unitree version authority exists")

    manifest_relative = "env/robot/third_party_robot_dependencies.yaml"
    manifest_path = _strict_file(root, manifest_relative)
    value = _load_manifest(manifest_path)
    if set(value) != TOP_LEVEL_FIELDS:
        raise RobotDependencyError("dependency manifest top-level fields differ")
    if value.get("schema_version") != "p8.robot-dependencies.v1":
        raise RobotDependencyError("dependency manifest schema version differs")
    if value.get("manifest_sha256") != semantic_sha256(
        value, exclude_fields=frozenset({"manifest_sha256"})
    ):
        raise RobotDependencyError("dependency manifest self-hash mismatch")
    dependencies = value.get("dependencies")
    if not isinstance(dependencies, list) or len(dependencies) != 3:
        raise RobotDependencyError("dependency manifest must contain exactly three items")

    expected_evidence: set[str] = set()
    for dependency, dependency_id in zip(dependencies, DEPENDENCY_IDS, strict=True):
        if not isinstance(dependency, dict) or set(dependency) != DEPENDENCY_FIELDS:
            raise RobotDependencyError(f"{dependency_id} dependency fields differ")
        if dependency.get("dependency_id") != dependency_id:
            raise RobotDependencyError(f"{dependency_id} dependency order differs")
        stem = dependency_id.lower()
        license_source = f"env/robot/dependency_evidence/{stem}.LICENSE.txt"
        license_release = f"environment/dependency_evidence/{stem}.LICENSE.txt"
        if (
            dependency.get("license_evidence_source_path") != license_source
            or dependency.get("license_evidence_release_path") != license_release
        ):
            raise RobotDependencyError(f"{dependency_id} license evidence path differs")
        license_path = _strict_file(root, license_source)
        license_digest = dependency.get("license_evidence_raw_sha256")
        if (
            not isinstance(license_digest, str)
            or SHA256.fullmatch(license_digest) is None
            or license_digest != _raw_sha256(license_path)
        ):
            raise RobotDependencyError(f"{dependency_id} license evidence hash mismatch")
        expected_evidence.add(license_source.removeprefix("env/robot/dependency_evidence/"))

        identity = (
            dependency.get("repository_url"),
            dependency.get("commit_sha40"),
            dependency.get("license_spdx"),
            dependency.get("patch_status"),
        )
        if SENTINEL in identity:
            if identity != (SENTINEL, SENTINEL, SENTINEL, SENTINEL):
                raise RobotDependencyError(f"{dependency_id} has a partial UNSET identity")
            if not allow_unset:
                raise RobotDependencyError(f"{dependency_id} is not integrated")
            if any(
                dependency.get(field) is not None
                for field in ("patch_source_path", "patch_release_path", "patch_raw_sha256")
            ):
                raise RobotDependencyError(f"{dependency_id} UNSET patch fields are not null")
            if license_path.read_bytes() != f"{SENTINEL}\n".encode():
                raise RobotDependencyError(f"{dependency_id} UNSET license evidence differs")
            continue

        repository_url, commit, license_spdx, patch_status = identity
        if not isinstance(repository_url, str) or REPOSITORY_URL.fullmatch(repository_url) is None:
            raise RobotDependencyError(f"{dependency_id} repository URL is not absolute")
        if not isinstance(commit, str) or COMMIT.fullmatch(commit) is None:
            raise RobotDependencyError(f"{dependency_id} commit is not full lower-case SHA-1")
        if not isinstance(license_spdx, str) or not license_spdx:
            raise RobotDependencyError(f"{dependency_id} license SPDX is empty")
        if license_path.read_bytes() == f"{SENTINEL}\n".encode():
            raise RobotDependencyError(f"{dependency_id} license evidence is still UNSET")
        if patch_status == "CLEAN":
            if any(
                dependency.get(field) is not None
                for field in ("patch_source_path", "patch_release_path", "patch_raw_sha256")
            ):
                raise RobotDependencyError(f"{dependency_id} CLEAN patch fields are not null")
        elif patch_status == "PATCHED":
            patch_source = f"env/robot/dependency_evidence/patches/{stem}.patch"
            patch_release = f"environment/dependency_evidence/patches/{stem}.patch"
            if (
                dependency.get("patch_source_path") != patch_source
                or dependency.get("patch_release_path") != patch_release
            ):
                raise RobotDependencyError(f"{dependency_id} patch paths differ")
            patch_path = _strict_file(root, patch_source)
            patch_digest = dependency.get("patch_raw_sha256")
            if (
                not isinstance(patch_digest, str)
                or SHA256.fullmatch(patch_digest) is None
                or patch_digest != _raw_sha256(patch_path)
            ):
                raise RobotDependencyError(f"{dependency_id} patch hash mismatch")
            expected_evidence.add(
                patch_source.removeprefix("env/robot/dependency_evidence/")
            )
        else:
            raise RobotDependencyError(f"{dependency_id} patch status is invalid")

    evidence_root = root / "env/robot/dependency_evidence"
    if evidence_root.is_symlink() or not evidence_root.is_dir():
        raise RobotDependencyError("dependency evidence root is missing or unsafe")
    paths = tuple(evidence_root.rglob("*"))
    if any(path.is_symlink() for path in paths):
        raise RobotDependencyError("dependency evidence tree contains a symlink")
    actual_evidence = {
        path.relative_to(evidence_root).as_posix() for path in paths if path.is_file()
    }
    if actual_evidence != expected_evidence:
        raise RobotDependencyError("dependency evidence exact allowlist differs")
    return value
