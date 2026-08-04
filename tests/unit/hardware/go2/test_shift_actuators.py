from __future__ import annotations

from dataclasses import replace

import pytest

from calibagent.hardware.go2.canonical import semantic_sha256
from calibagent.hardware.go2.contracts import ChangeoverIdentity, OperatorGateReceipt
from calibagent.hardware.go2.shift_actuators import (
    EvidenceItem,
    HumanApproval,
    ManualEvidenceActuator,
    R1ActuatorConfig,
    R1CommandGainActuator,
    TransformReadback,
    build_evidence_bundle,
    build_shift_receipt,
    evidence_content_sha256,
    verify_receipt_hash,
)

SHA = "a" * 64


def identity(shift_id: str, *, action="apply", kind="APPLY") -> ChangeoverIdentity:
    unit = f"SHIFT/run/{shift_id}/block/method/CHANGEOVER/{kind}"
    return ChangeoverIdentity(
        dataset_role="TEST_FIXTURE",
        run_id="run",
        session_id="SHIFT/run/session",
        block_id="block",
        method_id="full",
        shift_id=shift_id,
        changeover_unit_id=unit,
        changeover_kind=kind,
        changeover_attempt_index=1,
        changeover_uid=f"{unit}/ATTEMPT/001",
        retry_of_changeover_uid=None,
        parent_changeover_uid=None,
        action=action,
        phase="actuate",
    )


def evidence(changeover, context, required=("zero_confirmation",)):
    items = tuple(
        EvidenceItem(name, f"evidence://{name}", semantic_sha256(name)) for name in required
    )
    content = evidence_content_sha256(
        changeover_uid=changeover.changeover_uid,
        phase="precheck" if context == "NOMINAL" else "postcheck",
        shift_id=changeover.shift_id,
        context_state=context,
        items=items,
    )
    operator = HumanApproval("operator", "operator-1", "key-1", content, "b" * 64)
    safety = HumanApproval("safety_operator", "safety-1", "key-2", content, "c" * 64)
    return build_evidence_bundle(
        changeover_uid=changeover.changeover_uid,
        phase="precheck" if context == "NOMINAL" else "postcheck",
        shift_id=changeover.shift_id,
        context_state=context,
        items=items,
        required_evidence_types=required,
        operator_approval=operator,
        safety_operator_approval=safety,
    )


def gate(changeover, bundle):
    return OperatorGateReceipt(
        receipt_id="gate-1",
        receipt_sequence=1,
        action="CHANGEOVER",
        identity_kind="changeover",
        identity_id=changeover.changeover_uid,
        operator_id="operator-1",
        safety_operator_id="safety-1",
        operator_approval_path="approval/operator.json",
        operator_approval_sha256="b" * 64,
        safety_operator_approval_path="approval/safety.json",
        safety_operator_approval_sha256="c" * 64,
        accepted=True,
        referenced_report_sha256=SHA,
        evidence_sha256=bundle.bundle_sha256,
        payload_schema="p8.gate.changeover.v1",
        payload={},
        payload_sha256=SHA,
        created_utc="2026-08-04T00:00:00Z",
        created_monotonic_ns=1,
        previous_receipt_sha256="0" * 64,
        receipt_sha256="e" * 64,
    )


class FakeRelay:
    def __init__(self, nominal_id, nominal_hash, shifted_id, shifted_hash):
        self.nominal_id = nominal_id
        self.nominal_hash = nominal_hash
        self.shifted_id = shifted_id
        self.shifted_hash = shifted_hash
        self.current = TransformReadback(nominal_id, nominal_hash, 1)
        self.activation_count = 0

    def readback(self):
        return self.current

    def activate(self, transform_id, matrix_row_major):
        assert transform_id == self.shifted_id and len(matrix_row_major) == 9
        self.activation_count += 1
        self.current = TransformReadback(self.shifted_id, self.shifted_hash, 2)
        return self.current

    def restore_identity(self, transform_id):
        assert transform_id == self.nominal_id
        self.activation_count += 1
        self.current = TransformReadback(self.nominal_id, self.nominal_hash, 3)
        return self.current


def test_r1_software_actuator_requires_identity_and_hash_bound_readback() -> None:
    matrix = (1.1, 0.0, 0.0, 0.0, 0.9, 0.0, 0.0, 0.0, 1.0)
    matrix_hash = semantic_sha256(matrix)
    nominal_hash = semantic_sha256((1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0))
    relay = FakeRelay("identity", nominal_hash, "r1-shift", matrix_hash)
    actuator = R1CommandGainActuator(
        R1ActuatorConfig("r1-shift", matrix, matrix_hash, "identity", nominal_hash), relay
    )
    changeover = identity("R1_command_gain_coupling")
    pre = evidence(changeover, "NOMINAL")

    actuation = actuator.apply(changeover, gate(changeover, pre), pre)

    assert relay.activation_count == 1
    assert actuation.readback_sha256 == matrix_hash
    verify_receipt_hash(actuation)
    post = evidence(changeover, "SHIFTED")
    receipt = build_shift_receipt(
        actuation=actuation,
        pre_evidence=pre,
        post_evidence=post,
        expected_before="NOMINAL",
        expected_after="SHIFTED",
        effective_for_protocol=True,
    )
    verify_receipt_hash(receipt)


def test_r1_rejects_gate_mismatch_before_relay_activation() -> None:
    matrix = (1.1, 0.0, 0.0, 0.0, 0.9, 0.0, 0.0, 0.0, 1.0)
    matrix_hash = semantic_sha256(matrix)
    relay = FakeRelay("identity", SHA, "r1-shift", matrix_hash)
    actuator = R1CommandGainActuator(
        R1ActuatorConfig("r1-shift", matrix, matrix_hash, "identity", SHA), relay
    )
    changeover = identity("R1_command_gain_coupling")
    pre = evidence(changeover, "NOMINAL")

    with pytest.raises(ValueError, match="operator gate"):
        actuator.apply(changeover, replace(gate(changeover, pre), accepted=False), pre)
    assert relay.activation_count == 0


def test_r1_restore_is_explicit_and_readback_bound() -> None:
    matrix = (1.1, 0.0, 0.0, 0.0, 0.9, 0.0, 0.0, 0.0, 1.0)
    matrix_hash = semantic_sha256(matrix)
    nominal_hash = semantic_sha256((1.0,) * 9)
    relay = FakeRelay("identity", nominal_hash, "r1-shift", matrix_hash)
    relay.current = TransformReadback("r1-shift", matrix_hash, 1)
    actuator = R1CommandGainActuator(
        R1ActuatorConfig("r1-shift", matrix, matrix_hash, "identity", nominal_hash), relay
    )
    changeover = identity("R1_command_gain_coupling", action="restore", kind="RESTORE")
    pre = evidence(changeover, "SHIFTED")

    receipt = actuator.restore(changeover, gate(changeover, pre), pre)

    assert receipt.action == "restore"
    assert receipt.readback_sha256 == nominal_hash
    assert relay.activation_count == 1


@pytest.mark.parametrize(
    ("shift_id", "required"),
    [
        ("R2_payload_com", ("mass_measurement", "com_coordinates", "installation_photo")),
        ("R3_surface_friction", ("material_batch", "friction_proxy", "surface_photo")),
        ("R4_mixed_context", ("r2_sub_bundle", "r3_sub_bundle", "pre_task", "post_task")),
    ],
)
def test_r2_r3_r4_only_commit_externally_evidenced_manual_actions(shift_id, required) -> None:
    changeover = identity(shift_id)
    bundle = evidence(changeover, "NOMINAL", required)
    actuator = ManualEvidenceActuator(shift_id, required)

    receipt = actuator.commit_manual_action(
        changeover,
        gate(changeover, bundle),
        bundle,
        manual_action_ref_sha256="d" * 64,
        completed_monotonic_ns=10,
    )

    assert receipt.actuator_kind == "MANUAL_EVIDENCE_BOUND"
    assert receipt.manual_action_ref_sha256 == "d" * 64
    verify_receipt_hash(receipt)


def test_manual_actuator_fails_closed_when_frozen_evidence_is_missing() -> None:
    changeover = identity("R2_payload_com")
    bundle = evidence(changeover, "NOMINAL", ("mass_measurement",))
    actuator = ManualEvidenceActuator(
        "R2_payload_com", ("mass_measurement", "installation_photo")
    )

    with pytest.raises(ValueError, match="missing required"):
        actuator.commit_manual_action(
            changeover,
            gate(changeover, bundle),
            bundle,
            manual_action_ref_sha256="d" * 64,
            completed_monotonic_ns=10,
        )


def test_evidence_approvals_must_be_distinct_and_sign_same_preimage() -> None:
    changeover = identity("R2_payload_com")
    item = EvidenceItem("mass", "evidence://mass", "a" * 64)
    content = evidence_content_sha256(
        changeover_uid=changeover.changeover_uid,
        phase="precheck",
        shift_id=changeover.shift_id,
        context_state="NOMINAL",
        items=(item,),
    )
    operator = HumanApproval("operator", "same", "same-key", content, "b" * 64)
    safety = HumanApproval("safety_operator", "same", "same-key", content, "c" * 64)

    with pytest.raises(ValueError, match="distinct"):
        build_evidence_bundle(
            changeover_uid=changeover.changeover_uid,
            phase="precheck",
            shift_id=changeover.shift_id,
            context_state="NOMINAL",
            items=(item,),
            required_evidence_types=("mass",),
            operator_approval=operator,
            safety_operator_approval=safety,
        )


def test_evidence_and_actuator_structural_guards_reject_malformed_inputs() -> None:
    with pytest.raises(ValueError, match="cannot be empty"):
        EvidenceItem("", "", "a" * 64)
    with pytest.raises(ValueError, match="SHA-256"):
        EvidenceItem("mass", "evidence://mass", "bad")
    with pytest.raises(ValueError, match="only valid"):
        ManualEvidenceActuator("R1_command_gain_coupling", ("x",))
    with pytest.raises(ValueError, match="requires frozen"):
        ManualEvidenceActuator("R2_payload_com", ())

    changeover = identity("R2_payload_com")
    item = EvidenceItem("mass", "evidence://mass", "a" * 64)
    with pytest.raises(ValueError, match="unique"):
        evidence_content_sha256(
            changeover_uid=changeover.changeover_uid,
            phase="precheck",
            shift_id=changeover.shift_id,
            context_state="NOMINAL",
            items=(item, item),
        )
    bundle = evidence(changeover, "NOMINAL", ("mass",))
    bad_approval = HumanApproval("operator", "operator-1", "key-1", "f" * 64, "b" * 64)
    with pytest.raises(ValueError, match="same evidence"):
        build_evidence_bundle(
            changeover_uid=changeover.changeover_uid,
            phase="precheck",
            shift_id=changeover.shift_id,
            context_state="NOMINAL",
            items=bundle.items,
            required_evidence_types=("mass",),
            operator_approval=bad_approval,
            safety_operator_approval=bundle.safety_operator_approval,
        )
