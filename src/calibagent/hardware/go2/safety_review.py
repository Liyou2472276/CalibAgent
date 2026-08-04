"""Blind-review bundle shape checks that exclude method and outcome leakage."""

from __future__ import annotations

from collections.abc import Mapping

from calibagent.hardware.go2.canonical import semantic_sha256
from calibagent.hardware.go2.contracts import JSONValue

FORBIDDEN_BLIND_KEYS = frozenset(
    {
        "run_id", "session_id", "block_id", "method_id", "scientific_unit_id",
        "attempt_uid", "command", "posterior", "algorithm_outcome", "endpoint_metric",
    }
)


class BlindReviewError(ValueError):
    """A safety bundle can reveal assignment/outcome or lacks frozen evidence."""


def validate_blind_payload(payload: Mapping[str, JSONValue]) -> str:
    """Recursively reject identity/outcome fields and return the neutral semantic hash."""

    def walk(value: JSONValue, path: str) -> None:
        if isinstance(value, dict):
            leaking = FORBIDDEN_BLIND_KEYS.intersection(value)
            if leaking:
                raise BlindReviewError(f"{path}: forbidden blind-review keys {sorted(leaking)}")
            for key, item in value.items():
                walk(item, f"{path}.{key}")
        elif isinstance(value, list):
            for index, item in enumerate(value):
                walk(item, f"{path}[{index}]")

    if payload.get("schema_version") != "p8.safety-review-bundle.v1":
        raise BlindReviewError("bundle schema_version mismatch")
    walk(dict(payload), "bundle")
    return semantic_sha256(payload)
