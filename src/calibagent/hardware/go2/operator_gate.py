"""Human approval request, Ed25519 signing, and offline verification contracts."""

from __future__ import annotations

import base64
import hashlib
import secrets
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Any

import yaml
from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric.ed25519 import (
    Ed25519PrivateKey,
    Ed25519PublicKey,
)

from calibagent.hardware.go2.canonical import semantic_sha256

DOMAIN = b"CalibAgent-P8-HumanApproval-v1\0"
GATE_ROLES: dict[str, tuple[str, ...]] = {
    "A": ("software_lead",),
    "B": ("deployment_lead", "safety_operator"),
    "C": ("hardware_lead", "safety_lead"),
    "D": ("data_lead", "pi", "safety_lead", "software_lead"),
}


class ApprovalError(ValueError):
    """An approval is malformed, untrusted, expired, or incorrectly signed."""


def raw_sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def parse_utc(value: object) -> datetime:
    if not isinstance(value, str) or len(value) != 20 or not value.endswith("Z"):
        raise ApprovalError("UTC values must use YYYY-MM-DDTHH:MM:SSZ")
    try:
        return datetime.strptime(value, "%Y-%m-%dT%H:%M:%SZ").replace(tzinfo=timezone.utc)
    except ValueError as error:
        raise ApprovalError("invalid UTC value") from error


def format_utc(value: datetime) -> str:
    return value.astimezone(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def load_registry(path: Path) -> dict[str, Any]:
    resolved = path.resolve(strict=True)
    value = yaml.safe_load(resolved.read_text(encoding="utf-8"))
    if not isinstance(value, dict) or value.get("schema_version") != "p8.human-trust-registry.v1":
        raise ApprovalError("invalid human trust registry")
    if set(value) != {
        "schema_version", "registry_id", "robot_id", "valid_from_utc", "valid_until_utc", "people"
    }:
        raise ApprovalError("human trust registry has unknown or missing fields")
    parse_utc(value["valid_from_utc"])
    parse_utc(value["valid_until_utc"])
    if not isinstance(value["people"], list):
        raise ApprovalError("registry people must be an array")
    return value


def _person(registry: dict[str, Any], person_id: str, role: str) -> dict[str, Any]:
    matches: list[dict[str, Any]] = []
    for item in registry["people"]:
        if isinstance(item, dict) and item.get("person_id") == person_id:
            matches.append(item)
    if len(matches) != 1:
        raise ApprovalError("person_id is not uniquely trusted")
    person = matches[0]
    if person.get("revoked") is not False or role not in person.get("roles", []):
        raise ApprovalError("person is revoked or is not trusted for the requested role")
    return person


def prepare_gate_request(
    report: dict[str, Any], registry_path: Path, *, issued: datetime | None = None
) -> dict[str, Any]:
    gate_id = report.get("gate_id")
    if gate_id not in GATE_ROLES or report.get("report_preimage_sha256") is None:
        raise ApprovalError("subject is not an unsigned P8 gate report")
    if report.get("signatures") != []:
        raise ApprovalError("gate report is already signed")
    registry = load_registry(registry_path)
    if registry["robot_id"] != report.get("robot_id"):
        raise ApprovalError("gate report and trust registry robot_id differ")
    now = (issued or datetime.now(timezone.utc)).replace(microsecond=0)
    expires = now + timedelta(days=7)
    request: dict[str, Any] = {
        "schema_version": "p8.human-approval-request.v1",
        "request_id": f"P8-GATE/{gate_id}/{report['report_preimage_sha256'][:16]}",
        "approval_purpose": "GATE_REPORT",
        "subject_kind": "GATE_REPORT_PREIMAGE",
        "subject_id": gate_id,
        "subject_sha256": report["report_preimage_sha256"],
        "robot_id": report["robot_id"],
        "run_id": report["run_id"],
        "dataset_role": report["dataset_role"],
        "required_roles": list(GATE_ROLES[gate_id]),
        "minimum_distinct_people": len(GATE_ROLES[gate_id]),
        "minimum_distinct_keys": len(GATE_ROLES[gate_id]),
        "issued_utc": format_utc(now),
        "expires_utc": format_utc(expires),
        "trust_registry_sha256": raw_sha256(registry_path),
        "request_sha256": "",
    }
    request["request_sha256"] = semantic_sha256(
        request, exclude_fields=frozenset({"request_sha256"})
    )
    return request


def _private_key(raw: bytes) -> Ed25519PrivateKey:
    # A raw Ed25519 seed is arbitrary binary.  In particular, leading or
    # trailing bytes may have ASCII whitespace values and must not be stripped.
    if len(raw) == 32:
        return Ed25519PrivateKey.from_private_bytes(raw)
    stripped = raw.strip()
    if stripped.startswith(b"-----BEGIN"):
        key = serialization.load_pem_private_key(stripped, password=None)
        if not isinstance(key, Ed25519PrivateKey):
            raise ApprovalError("private key is not Ed25519")
        return key
    try:
        decoded = base64.b64decode(stripped, validate=True)
    except ValueError:
        decoded = stripped
    if len(decoded) != 32:
        raise ApprovalError("private key fd must contain a raw/base64 32-byte Ed25519 seed")
    return Ed25519PrivateKey.from_private_bytes(decoded)


def sign_request(
    request: dict[str, Any],
    registry_path: Path,
    *,
    person_id: str,
    role: str,
    private_key_bytes: bytes,
    issued: datetime | None = None,
    nonce_hex: str | None = None,
) -> dict[str, Any]:
    verify_request(request, registry_path)
    registry = load_registry(registry_path)
    person = _person(registry, person_id, role)
    if role not in request["required_roles"]:
        raise ApprovalError("role is not required by this request")
    now = (issued or datetime.now(timezone.utc)).replace(microsecond=0)
    request_start = parse_utc(request["issued_utc"])
    request_end = parse_utc(request["expires_utc"])
    if not request_start <= now < request_end:
        raise ApprovalError("approval issue time is outside the request validity window")
    nonce = nonce_hex or secrets.token_hex(16)
    if len(nonce) != 32 or any(character not in "0123456789abcdef" for character in nonce):
        raise ApprovalError("nonce must be 128-bit lowercase hexadecimal")
    approval: dict[str, Any] = {
        "schema_version": "p8.human-approval.v1",
        "approval_id": f"{request['request_id']}/{person_id}/{role}/{nonce}",
        "approval_purpose": request["approval_purpose"],
        "subject_kind": request["subject_kind"],
        "subject_id": request["subject_id"],
        "subject_sha256": request["subject_sha256"],
        "robot_id": request["robot_id"],
        "run_id": request["run_id"],
        "dataset_role": request["dataset_role"],
        "person_id": person_id,
        "key_id": person["key_id"],
        "role": role,
        "issued_utc": format_utc(now),
        "expires_utc": request["expires_utc"],
        "nonce_hex": nonce,
        "trust_registry_sha256": request["trust_registry_sha256"],
        "approval_request_sha256": request["request_sha256"],
        "payload_sha256": "",
        "signature_ed25519_base64": "",
        "approval_sha256": "",
    }
    approval["payload_sha256"] = semantic_sha256(
        approval,
        exclude_fields=frozenset(
            {"payload_sha256", "signature_ed25519_base64", "approval_sha256"}
        ),
    )
    key = _private_key(private_key_bytes)
    signature = key.sign(DOMAIN + bytes.fromhex(approval["payload_sha256"]))
    expected_public = base64.b64decode(person["ed25519_public_key_base64"], validate=True)
    public = key.public_key().public_bytes(
        encoding=serialization.Encoding.Raw, format=serialization.PublicFormat.Raw
    )
    if public != expected_public:
        raise ApprovalError("private key does not match the trusted public key")
    approval["signature_ed25519_base64"] = base64.b64encode(signature).decode("ascii")
    approval["approval_sha256"] = semantic_sha256(
        approval, exclude_fields=frozenset({"approval_sha256"})
    )
    return approval


def verify_request(request: dict[str, Any], registry_path: Path) -> None:
    expected = semantic_sha256(request, exclude_fields=frozenset({"request_sha256"}))
    if request.get("request_sha256") != expected:
        raise ApprovalError("approval request self-hash mismatch")
    if request.get("trust_registry_sha256") != raw_sha256(registry_path):
        raise ApprovalError("approval request trust-registry hash mismatch")
    roles = request.get("required_roles")
    gate_id_value = request.get("subject_id")
    gate_id = gate_id_value if isinstance(gate_id_value, str) else ""
    if request.get("approval_purpose") != "GATE_REPORT" or roles != list(GATE_ROLES.get(gate_id, ())):
        raise ApprovalError("approval request gate role contract mismatch")
    issued = parse_utc(request.get("issued_utc"))
    expires = parse_utc(request.get("expires_utc"))
    if not issued < expires or expires - issued > timedelta(days=7):
        raise ApprovalError("approval request TTL is invalid")


def verify_approval(
    approval: dict[str, Any], request: dict[str, Any], registry_path: Path
) -> None:
    verify_request(request, registry_path)
    for field in (
        "approval_purpose", "subject_kind", "subject_id", "subject_sha256", "robot_id",
        "run_id", "dataset_role", "trust_registry_sha256",
    ):
        if approval.get(field) != request.get(field):
            raise ApprovalError(f"approval/request mismatch: {field}")
    if approval.get("approval_request_sha256") != request["request_sha256"]:
        raise ApprovalError("approval request reference mismatch")
    person_id = approval.get("person_id")
    role = approval.get("role")
    if not isinstance(person_id, str) or not isinstance(role, str):
        raise ApprovalError("approval person_id/role must be strings")
    person = _person(load_registry(registry_path), person_id, role)
    if approval.get("key_id") != person["key_id"]:
        raise ApprovalError("approval key_id mismatch")
    payload = semantic_sha256(
        approval,
        exclude_fields=frozenset(
            {"payload_sha256", "signature_ed25519_base64", "approval_sha256"}
        ),
    )
    if approval.get("payload_sha256") != payload:
        raise ApprovalError("approval payload hash mismatch")
    final = semantic_sha256(approval, exclude_fields=frozenset({"approval_sha256"}))
    if approval.get("approval_sha256") != final:
        raise ApprovalError("approval self-hash mismatch")
    signature = base64.b64decode(approval.get("signature_ed25519_base64", ""), validate=True)
    public = base64.b64decode(person["ed25519_public_key_base64"], validate=True)
    try:
        Ed25519PublicKey.from_public_bytes(public).verify(
            signature, DOMAIN + bytes.fromhex(payload)
        )
    except (InvalidSignature, ValueError) as error:
        raise ApprovalError("approval Ed25519 signature is invalid") from error
    if not parse_utc(request["issued_utc"]) <= parse_utc(approval.get("issued_utc")):
        raise ApprovalError("approval predates its request")
    if parse_utc(approval.get("expires_utc")) > parse_utc(request["expires_utc"]):
        raise ApprovalError("approval exceeds request expiry")
