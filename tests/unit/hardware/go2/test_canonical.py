from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

import pytest

from calibagent.hardware.go2.canonical import (
    CanonicalizationError,
    canonical_json,
    semantic_sha256,
)


@pytest.mark.parametrize(
    ("value", "expected"),
    [
        (333333333.33333329, b"333333333.3333333"),
        (1e30, b"1e+30"),
        (4.5, b"4.5"),
        (4.0, b"4"),
        (2e-3, b"0.002"),
        (1e-7, b"1e-7"),
        (1e-6, b"0.000001"),
        (1e20, b"100000000000000000000"),
        (1e21, b"1e+21"),
        (5e-324, b"5e-324"),
    ],
)
def test_jcs_number_rendering(value: float, expected: bytes) -> None:
    assert canonical_json(value) == expected


def test_jcs_utf16_property_order_and_escaping() -> None:
    value = {"\U0001f600": 4, "\u20ac": 3, "\u0080": 2, "a": "\n"}
    assert canonical_json(value) == (
        b'{"a":"\\n","\xc2\x80":2,"\xe2\x82\xac":3,"\xf0\x9f\x98\x80":4}'
    )


@pytest.mark.parametrize("value", [float("nan"), float("inf"), float("-inf"), -0.0])
def test_jcs_rejects_forbidden_floats(value: float) -> None:
    with pytest.raises(CanonicalizationError):
        canonical_json(value)


@pytest.mark.parametrize(
    "value",
    ["e\u0301", "\ud800", {1: "not-a-string-key"}, 9_007_199_254_740_992, object()],
)
def test_jcs_rejects_values_outside_the_p8_domain(value: object) -> None:
    with pytest.raises(CanonicalizationError):
        canonical_json(value)


@dataclass(frozen=True)
class DetachedRecord:
    value: int
    record_sha256: str


def test_detached_semantic_hash_excludes_only_named_fields() -> None:
    first = DetachedRecord(7, "a" * 64)
    second = DetachedRecord(7, "b" * 64)
    assert semantic_sha256(first, exclude_fields=frozenset({"record_sha256"})) == semantic_sha256(
        second, exclude_fields=frozenset({"record_sha256"})
    )
    assert semantic_sha256(first) != semantic_sha256(second)


def test_jcs_covers_enum_small_exponent_and_invalid_detached_target() -> None:
    class Value(Enum):
        ITEM = "item"

    assert canonical_json(Value.ITEM) == b'"item"'
    assert canonical_json(1e-5) == b"0.00001"
    with pytest.raises(CanonicalizationError, match="requires an object"):
        semantic_sha256([1], exclude_fields=frozenset({"value"}))
