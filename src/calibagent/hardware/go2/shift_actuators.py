"""Fail-closed P8 SHIFT evidence gates and actuator boundaries.

R1 is an injected software relay operation.  R2--R4 remain explicit manual
operations: this module verifies immutable evidence and receipts but never
pretends to weigh a payload, inspect a material, or move hardware.
"""

from __future__ import annotations

import math
import re
from collections.abc import Sequence
from dataclasses import asdict, dataclass
from typing import Literal, Protocol

from calibagent.hardware.go2.canonical import semantic_sha256
from calibagent.hardware.go2.contracts import ChangeoverIdentity, OperatorGateReceipt
from calibagent.hardware.go2.schedule import SHIFT_IDS

SHA256 = re.compile(r"^[0-9a-f]{64}$")
ContextState = Literal["NOMINAL", "SHIFTED", "UNKNOWN"]


def _require_sha256(value: str, name: str) -> None:
    if not SHA256.fullmatch(value):
        raise ValueError(f"{name} must be a lowercase SHA-256")


@dataclass(frozen=True)
class EvidenceItem:
    evidence_type: str
    uri: str
    file_sha256: str

    def __post_init__(self) -> None:
        if not self.evidence_type or not self.uri:
            raise ValueError("evidence item type and URI cannot be empty")
        _require_sha256(self.file_sha256, "evidence file hash")


@dataclass(frozen=True)
class HumanApproval:
    role: Literal["operator", "safety_operator"]
    person_id: str
    key_id: str
    approval_request_sha256: str
    signature_ref_sha256: str

    def __post_init__(self) -> None:
        if not self.person_id or not self.key_id:
            raise ValueError("approval person and key cannot be empty")
        _require_sha256(self.approval_request_sha256, "approval request hash")
        _require_sha256(self.signature_ref_sha256, "approval signature reference hash")


@dataclass(frozen=True)
class EvidenceBundle:
    changeover_uid: str
    phase: Literal["precheck", "postcheck"]
    shift_id: str
    context_state: ContextState
    items: tuple[EvidenceItem, ...]
    content_preimage_sha256: str
    operator_approval: HumanApproval
    safety_operator_approval: HumanApproval
    bundle_sha256: str


def evidence_content_sha256(
    *,
    changeover_uid: str,
    phase: Literal["precheck", "postcheck"],
    shift_id: str,
    context_state: ContextState,
    items: Sequence[EvidenceItem],
) -> str:
    if shift_id not in SHIFT_IDS or not changeover_uid or not items:
        raise ValueError("evidence content identity or items are incomplete")
    if len({item.evidence_type for item in items}) != len(items):
        raise ValueError("evidence content types must be unique")
    return semantic_sha256(
        {
            "changeover_uid": changeover_uid,
            "phase": phase,
            "shift_id": shift_id,
            "context_state": context_state,
            "items": tuple(items),
        }
    )


def build_evidence_bundle(
    *,
    changeover_uid: str,
    phase: Literal["precheck", "postcheck"],
    shift_id: str,
    context_state: ContextState,
    items: Sequence[EvidenceItem],
    required_evidence_types: Sequence[str],
    operator_approval: HumanApproval,
    safety_operator_approval: HumanApproval,
) -> EvidenceBundle:
    item_tuple = tuple(items)
    content_hash = evidence_content_sha256(
        changeover_uid=changeover_uid,
        phase=phase,
        shift_id=shift_id,
        context_state=context_state,
        items=item_tuple,
    )
    present = {item.evidence_type for item in item_tuple}
    required = set(required_evidence_types)
    if not required or not required.issubset(present):
        raise ValueError("evidence bundle is missing a frozen required evidence type")
    if (
        operator_approval.role != "operator"
        or safety_operator_approval.role != "safety_operator"
        or operator_approval.person_id == safety_operator_approval.person_id
        or operator_approval.key_id == safety_operator_approval.key_id
    ):
        raise ValueError("changeover requires distinct operator and safety-operator approvals")
    if (
        operator_approval.approval_request_sha256 != content_hash
        or safety_operator_approval.approval_request_sha256 != content_hash
    ):
        raise ValueError("both approvals must sign the same evidence content preimage")
    preimage = {
        "changeover_uid": changeover_uid,
        "phase": phase,
        "shift_id": shift_id,
        "context_state": context_state,
        "items": item_tuple,
        "content_preimage_sha256": content_hash,
        "operator_approval": operator_approval,
        "safety_operator_approval": safety_operator_approval,
    }
    return EvidenceBundle(
        changeover_uid,
        phase,
        shift_id,
        context_state,
        item_tuple,
        content_hash,
        operator_approval,
        safety_operator_approval,
        semantic_sha256(preimage),
    )


def require_changeover_gate(
    gate: OperatorGateReceipt,
    identity: ChangeoverIdentity,
    evidence: EvidenceBundle,
) -> None:
    if (
        not gate.accepted
        or gate.identity_kind != "changeover"
        or gate.identity_id != identity.changeover_uid
        or gate.evidence_sha256 != evidence.bundle_sha256
        or gate.operator_id != evidence.operator_approval.person_id
        or gate.safety_operator_id != evidence.safety_operator_approval.person_id
    ):
        raise ValueError("operator gate is not bound to the changeover evidence and identity")


@dataclass(frozen=True)
class TransformReadback:
    transform_id: str
    matrix_sha256: str
    readback_monotonic_ns: int

    def __post_init__(self) -> None:
        if not self.transform_id or self.readback_monotonic_ns < 0:
            raise ValueError("transform readback identity or time is invalid")
        _require_sha256(self.matrix_sha256, "transform readback matrix hash")


class R1TransformRelay(Protocol):
    def readback(self) -> TransformReadback: ...

    def activate(
        self, transform_id: str, matrix_row_major: tuple[float, ...]
    ) -> TransformReadback: ...

    def restore_identity(self, transform_id: str) -> TransformReadback: ...


@dataclass(frozen=True)
class ActuationReceipt:
    changeover_uid: str
    action: Literal["apply", "restore"]
    actuator_kind: Literal["R1_SOFTWARE_RELAY", "MANUAL_EVIDENCE_BOUND"]
    gate_receipt_id: str
    evidence_bundle_sha256: str
    readback_transform_id: str | None
    readback_sha256: str | None
    manual_action_ref_sha256: str | None
    completed_monotonic_ns: int
    receipt_sha256: str


def _actuation_receipt(**values: object) -> ActuationReceipt:
    digest = semantic_sha256(values)
    return ActuationReceipt(receipt_sha256=digest, **values)  # type: ignore[arg-type]


@dataclass(frozen=True)
class R1ActuatorConfig:
    transform_id: str
    matrix_row_major: tuple[float, ...]
    matrix_sha256: str
    nominal_transform_id: str
    nominal_matrix_sha256: str

    def __post_init__(self) -> None:
        if len(self.matrix_row_major) != 9 or not all(
            math.isfinite(value) for value in self.matrix_row_major
        ):
            raise ValueError("R1 matrix must contain nine finite values")
        if not self.transform_id or not self.nominal_transform_id:
            raise ValueError("R1 transform IDs cannot be empty")
        _require_sha256(self.matrix_sha256, "R1 matrix hash")
        _require_sha256(self.nominal_matrix_sha256, "R1 nominal matrix hash")
        if semantic_sha256(self.matrix_row_major) != self.matrix_sha256:
            raise ValueError("R1 matrix hash differs from its canonical matrix")


class R1CommandGainActuator:
    def __init__(self, config: R1ActuatorConfig, relay: R1TransformRelay) -> None:
        self.config = config
        self.relay = relay

    def verify_nominal(self) -> TransformReadback:
        readback = self.relay.readback()
        if (
            readback.transform_id != self.config.nominal_transform_id
            or readback.matrix_sha256 != self.config.nominal_matrix_sha256
        ):
            raise RuntimeError("R1 precheck requires the frozen identity transform")
        return readback

    def apply(
        self,
        identity: ChangeoverIdentity,
        gate: OperatorGateReceipt,
        evidence: EvidenceBundle,
    ) -> ActuationReceipt:
        if identity.shift_id != "R1_command_gain_coupling" or identity.action != "apply":
            raise ValueError("R1 apply identity is invalid")
        require_changeover_gate(gate, identity, evidence)
        self.verify_nominal()
        readback = self.relay.activate(self.config.transform_id, self.config.matrix_row_major)
        if (
            readback.transform_id != self.config.transform_id
            or readback.matrix_sha256 != self.config.matrix_sha256
        ):
            raise RuntimeError("R1 relay readback differs from the frozen shifted transform")
        return _actuation_receipt(
            changeover_uid=identity.changeover_uid,
            action="apply",
            actuator_kind="R1_SOFTWARE_RELAY",
            gate_receipt_id=gate.receipt_id,
            evidence_bundle_sha256=evidence.bundle_sha256,
            readback_transform_id=readback.transform_id,
            readback_sha256=readback.matrix_sha256,
            manual_action_ref_sha256=None,
            completed_monotonic_ns=readback.readback_monotonic_ns,
        )

    def restore(
        self,
        identity: ChangeoverIdentity,
        gate: OperatorGateReceipt,
        evidence: EvidenceBundle,
    ) -> ActuationReceipt:
        if identity.shift_id != "R1_command_gain_coupling" or identity.action != "restore":
            raise ValueError("R1 restore identity is invalid")
        require_changeover_gate(gate, identity, evidence)
        readback = self.relay.restore_identity(self.config.nominal_transform_id)
        if (
            readback.transform_id != self.config.nominal_transform_id
            or readback.matrix_sha256 != self.config.nominal_matrix_sha256
        ):
            raise RuntimeError("R1 restore readback is not the frozen identity transform")
        return _actuation_receipt(
            changeover_uid=identity.changeover_uid,
            action="restore",
            actuator_kind="R1_SOFTWARE_RELAY",
            gate_receipt_id=gate.receipt_id,
            evidence_bundle_sha256=evidence.bundle_sha256,
            readback_transform_id=readback.transform_id,
            readback_sha256=readback.matrix_sha256,
            manual_action_ref_sha256=None,
            completed_monotonic_ns=readback.readback_monotonic_ns,
        )


class ManualEvidenceActuator:
    """R2--R4 boundary that accepts only an externally completed action receipt."""

    def __init__(self, shift_id: str, required_evidence_types: Sequence[str]) -> None:
        if shift_id not in SHIFT_IDS[1:]:
            raise ValueError("manual evidence actuator is only valid for R2 through R4")
        if not required_evidence_types:
            raise ValueError("manual evidence actuator requires frozen evidence types")
        self.shift_id = shift_id
        self.required_evidence_types = frozenset(required_evidence_types)

    def commit_manual_action(
        self,
        identity: ChangeoverIdentity,
        gate: OperatorGateReceipt,
        evidence: EvidenceBundle,
        *,
        manual_action_ref_sha256: str,
        completed_monotonic_ns: int,
    ) -> ActuationReceipt:
        if identity.shift_id != self.shift_id or completed_monotonic_ns < 0:
            raise ValueError("manual changeover identity or completion time is invalid")
        _require_sha256(manual_action_ref_sha256, "manual action receipt hash")
        require_changeover_gate(gate, identity, evidence)
        if not self.required_evidence_types.issubset(
            {item.evidence_type for item in evidence.items}
        ):
            raise ValueError("manual changeover is missing required physical evidence")
        return _actuation_receipt(
            changeover_uid=identity.changeover_uid,
            action=identity.action,
            actuator_kind="MANUAL_EVIDENCE_BOUND",
            gate_receipt_id=gate.receipt_id,
            evidence_bundle_sha256=evidence.bundle_sha256,
            readback_transform_id=None,
            readback_sha256=None,
            manual_action_ref_sha256=manual_action_ref_sha256,
            completed_monotonic_ns=completed_monotonic_ns,
        )


@dataclass(frozen=True)
class ShiftReceipt:
    changeover_uid: str
    action: Literal["apply", "restore"]
    status: Literal["complete", "technical_abort", "safety_abort"]
    protocol_complete: bool
    effective_for_protocol: bool
    context_before: ContextState
    context_after: ContextState
    pre_evidence_bundle_sha256: str
    actuation_receipt_sha256: str
    post_evidence_bundle_sha256: str
    receipt_sha256: str


def build_shift_receipt(
    *,
    actuation: ActuationReceipt,
    pre_evidence: EvidenceBundle,
    post_evidence: EvidenceBundle,
    expected_before: ContextState,
    expected_after: ContextState,
    effective_for_protocol: bool,
) -> ShiftReceipt:
    if (
        actuation.changeover_uid != pre_evidence.changeover_uid
        or actuation.changeover_uid != post_evidence.changeover_uid
        or actuation.evidence_bundle_sha256 != pre_evidence.bundle_sha256
        or pre_evidence.context_state != expected_before
        or post_evidence.context_state != expected_after
    ):
        raise ValueError("shift receipt inputs are not identity/context/hash bound")
    preimage = {
        "changeover_uid": actuation.changeover_uid,
        "action": actuation.action,
        "status": "complete",
        "protocol_complete": True,
        "effective_for_protocol": effective_for_protocol,
        "context_before": expected_before,
        "context_after": expected_after,
        "pre_evidence_bundle_sha256": pre_evidence.bundle_sha256,
        "actuation_receipt_sha256": actuation.receipt_sha256,
        "post_evidence_bundle_sha256": post_evidence.bundle_sha256,
    }
    return ShiftReceipt(receipt_sha256=semantic_sha256(preimage), **preimage)  # type: ignore[arg-type]


def verify_receipt_hash(receipt: ActuationReceipt | ShiftReceipt) -> None:
    values = asdict(receipt)
    expected = values.pop("receipt_sha256")
    if semantic_sha256(values) != expected:
        raise ValueError("receipt canonical preimage does not match its receipt SHA-256")
