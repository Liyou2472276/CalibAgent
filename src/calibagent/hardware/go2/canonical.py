"""Repository-owned JSON Canonicalization Scheme (RFC 8785) helpers."""

from __future__ import annotations

import hashlib
import json
import math
import unicodedata
from collections.abc import Mapping, Sequence
from dataclasses import asdict, is_dataclass
from enum import Enum
from typing import Any


class CanonicalizationError(ValueError):
    """Raised when a value is outside the I-JSON/JCS domain."""


def _validate_string(value: str) -> None:
    if unicodedata.normalize("NFC", value) != value:
        raise CanonicalizationError("JSON strings must already be Unicode NFC")
    for character in value:
        codepoint = ord(character)
        if 0xD800 <= codepoint <= 0xDFFF:
            raise CanonicalizationError("lone Unicode surrogate is not valid I-JSON")


def _serialize_float(value: float) -> str:
    if not math.isfinite(value):
        raise CanonicalizationError("NaN and infinity are not valid JCS numbers")
    if value == 0.0:
        if math.copysign(1.0, value) < 0.0:
            raise CanonicalizationError("negative zero is forbidden by the P8 contract")
        return "0"

    negative = value < 0.0
    magnitude = -value if negative else value
    shortest = repr(magnitude)
    if "e" in shortest:
        mantissa, exponent_text = shortest.split("e")
        exponent = int(exponent_text)
    else:
        mantissa = shortest
        exponent = None

    if 1e-6 <= magnitude < 1e21:
        if exponent is None:
            rendered = mantissa[:-2] if mantissa.endswith(".0") else mantissa
        else:
            digits = mantissa.replace(".", "")
            decimal_position = 1 + exponent
            if decimal_position <= 0:
                rendered = "0." + "0" * (-decimal_position) + digits
            elif decimal_position >= len(digits):
                rendered = digits + "0" * (decimal_position - len(digits))
            else:
                rendered = digits[:decimal_position] + "." + digits[decimal_position:]
    else:
        if exponent is None:
            integer, _, fraction = mantissa.partition(".")
            digits = (integer + fraction).lstrip("0")
            first = next(index for index, digit in enumerate(mantissa) if digit not in "0.")
            dot = mantissa.find(".")
            exponent = (dot if dot >= 0 else len(mantissa)) - first - (1 if dot > first else 0)
            rendered = digits[0]
            if len(digits) > 1:
                rendered += "." + digits[1:]
            rendered += f"e{'+' if exponent >= 0 else ''}{exponent}"
        else:
            rendered = mantissa + f"e{'+' if exponent >= 0 else ''}{exponent}"
    return ("-" if negative else "") + rendered


def _utf16_sort_key(value: str) -> bytes:
    return value.encode("utf-16-be")


def _coerce(value: Any) -> Any:
    if is_dataclass(value) and not isinstance(value, type):
        return asdict(value)
    if isinstance(value, Enum):
        return value.value
    return value


def _serialize(value: Any) -> str:
    value = _coerce(value)
    if value is None:
        return "null"
    if value is True:
        return "true"
    if value is False:
        return "false"
    if isinstance(value, str):
        _validate_string(value)
        return json.dumps(value, ensure_ascii=False, separators=(",", ":"))
    if isinstance(value, int):
        if abs(value) > 9_007_199_254_740_991:
            raise CanonicalizationError("integer is outside the exact IEEE-754 range")
        return str(value)
    if isinstance(value, float):
        return _serialize_float(value)
    if isinstance(value, Mapping):
        for key in value:
            if not isinstance(key, str):
                raise CanonicalizationError("JSON object keys must be strings")
            _validate_string(key)
        items = sorted(value.items(), key=lambda item: _utf16_sort_key(item[0]))
        return "{" + ",".join(f"{_serialize(key)}:{_serialize(item)}" for key, item in items) + "}"
    if isinstance(value, Sequence) and not isinstance(value, (str, bytes, bytearray)):
        return "[" + ",".join(_serialize(item) for item in value) + "]"
    raise CanonicalizationError(f"unsupported JSON value type: {type(value).__name__}")


def canonical_json(value: Any) -> bytes:
    """Return RFC 8785 canonical UTF-8 bytes after P8 domain validation."""

    return _serialize(value).encode("utf-8")


def semantic_sha256(value: Any, *, exclude_fields: frozenset[str] = frozenset()) -> str:
    """Hash a typed record, optionally excluding detached/self-hash fields."""

    value = _coerce(value)
    if exclude_fields:
        if not isinstance(value, Mapping):
            raise CanonicalizationError("detached field exclusion requires an object")
        value = {key: item for key, item in value.items() if key not in exclude_fields}
    return hashlib.sha256(canonical_json(value)).hexdigest()
