"""Write-once, fsync-backed artifact recorder used outside the watchdog path."""

from __future__ import annotations

import hashlib
import os
from dataclasses import dataclass
from pathlib import Path


class RecorderError(RuntimeError):
    """A recording target was unsafe, reused, or could not be persisted."""


@dataclass(frozen=True)
class RecordedArtifact:
    path: Path
    raw_sha256: str
    size_bytes: int


def write_once(root: Path, relative_path: str, raw: bytes, *, mode: int = 0o640) -> RecordedArtifact:
    """Persist bytes under root without symlinks, overwrite, or partial rename semantics."""

    resolved_root = root.resolve(strict=True)
    relative = Path(relative_path)
    if relative.is_absolute() or ".." in relative.parts or relative == Path("."):
        raise RecorderError("recording path must be a safe non-empty relative path")
    parent = resolved_root.joinpath(*relative.parts[:-1])
    parent.mkdir(parents=True, exist_ok=True)
    resolved_parent = parent.resolve(strict=True)
    if resolved_root != resolved_parent and resolved_root not in resolved_parent.parents:
        raise RecorderError("recording path escapes root")
    target = resolved_parent / relative.name
    descriptor = os.open(target, os.O_WRONLY | os.O_CREAT | os.O_EXCL, mode)
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(raw)
            stream.flush()
            os.fsync(stream.fileno())
        directory = os.open(resolved_parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)
    except BaseException:
        target.unlink(missing_ok=True)
        raise
    return RecordedArtifact(target, hashlib.sha256(raw).hexdigest(), len(raw))
