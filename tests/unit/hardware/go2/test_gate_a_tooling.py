from __future__ import annotations

import argparse
import base64
import hashlib
import json
import os
import subprocess
import sys
from copy import deepcopy
from datetime import datetime, timezone
from pathlib import Path

import pytest
import yaml
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

from calibagent.cli import (
    analyze_p8_confirmatory,
    audit_p8_cli_help,
    audit_p8_source,
    export_p8_delivery,
    freeze_p8_release,
    p8_config_validate,
    p8_generate_schedules,
    p8_preflight,
    p8_replay,
    p8_reset_abort,
    p8_retry_unit,
    p8_review_safety,
    p8_sign_approval,
    run_p8_nav,
    run_p8_shift,
    validate_p8_delivery,
)
from calibagent.eval.p8_real import summarize_gate
from calibagent.hardware.go2 import config as go2_config
from calibagent.hardware.go2 import release
from calibagent.hardware.go2.canonical import canonical_json, semantic_sha256
from calibagent.hardware.go2.operator_gate import (
    ApprovalError,
    load_registry,
    parse_utc,
    prepare_gate_request,
    sign_request,
    verify_approval,
    verify_request,
)
from calibagent.hardware.go2.recorder import RecorderError, write_once
from calibagent.hardware.go2.reset_coordinator import (
    ResetChallenge,
    ResetConflict,
    require_unchanged,
)
from calibagent.hardware.go2.safety_review import BlindReviewError, validate_blind_payload

ROOT = Path(__file__).resolve().parents[4]
CLI_MODULES = (
    p8_config_validate,
    p8_generate_schedules,
    p8_preflight,
    run_p8_nav,
    run_p8_shift,
    p8_retry_unit,
    p8_review_safety,
    p8_reset_abort,
    p8_sign_approval,
    p8_replay,
    export_p8_delivery,
    validate_p8_delivery,
    analyze_p8_confirmatory,
    freeze_p8_release,
)


@pytest.mark.parametrize("module", CLI_MODULES, ids=lambda module: module.__name__.split(".")[-1])
def test_all_public_p8_wrappers_have_side_effect_free_help(module: object) -> None:
    with pytest.raises(SystemExit) as caught:
        module.build_parser().parse_args(["--help"])  # type: ignore[attr-defined]
    assert caught.value.code == 0


@pytest.mark.parametrize(
    ("module", "argv"),
    (
        (p8_preflight, ["static-no-motion", "--config", "x", "--schedule", "x", "--release-root", "x", "--output-root", "x", "--robot-state-root", "x", "--dataset-role", "DEV", "--report", "x"]),
        (run_p8_nav, ["--config", "x", "--schedule", "x", "--release-root", "x", "--output-root", "x", "--robot-state-root", "x", "--approval-inbox", "x", "--dataset-role", "DEV", "--block-id", "b", "--report", "x"]),
        (run_p8_shift, ["--config", "x", "--schedule", "x", "--release-root", "x", "--output-root", "x", "--robot-state-root", "x", "--approval-inbox", "x", "--dataset-role", "DEV", "--shift-id", "R1_command_gain_coupling", "--block-id", "b", "--report", "x"]),
        (p8_retry_unit, ["--run-root", "x", "--release-root", "x", "--robot-state-root", "x", "--approval-inbox", "x", "--scientific-unit-id", "u", "--retry-request-uuid", "r", "--report", "x"]),
        (p8_replay, ["--run-root", "x", "--release-root", "x", "--run-id", "r", "--through-checkpoint", "latest", "--output", "x", "--verify-only"]),
        (validate_p8_delivery, ["--delivery-root", "x", "--frozen-release", "x", "--phase", "pre-lock", "--report", "x"]),
        (analyze_p8_confirmatory, ["--delivery-root", "x", "--input-lock-manifest", "x", "--data-lock-commit", "x", "--analysis-plan", "x", "--output", "x"]),
    ),
)
def test_not_yet_releasable_commands_fail_closed(module: object, argv: list[str]) -> None:
    with pytest.raises(RuntimeError):
        module.main(argv)  # type: ignore[attr-defined]


@pytest.mark.parametrize(
    ("module", "argv"),
    (
        (run_p8_nav, ["--config", "x", "--schedule", "x", "--release-root", "x", "--output-root", "x", "--robot-state-root", "x", "--approval-inbox", "x", "--dataset-role", "DEV", "--block-id", "b", "--report", "x", "--arm"]),
        (run_p8_shift, ["--config", "x", "--schedule", "x", "--release-root", "x", "--output-root", "x", "--robot-state-root", "x", "--approval-inbox", "x", "--dataset-role", "DEV", "--shift-id", "R1_command_gain_coupling", "--block-id", "b", "--report", "x", "--arm"]),
        (p8_retry_unit, ["--run-root", "x", "--release-root", "x", "--robot-state-root", "x", "--approval-inbox", "x", "--scientific-unit-id", "u", "--retry-request-uuid", "r", "--report", "x", "--arm"]),
    ),
)
def test_motion_entrypoints_refuse_arm_before_release(module: object, argv: list[str]) -> None:
    with pytest.raises(RuntimeError, match="arm"):
        module.main(argv)  # type: ignore[attr-defined]


@pytest.mark.parametrize("role", ("DEV", "CONFIRM"))
def test_schedule_cli_generates_exact_cardinalities(tmp_path: Path, role: str) -> None:
    qualifier = "dev" if role == "DEV" else "confirmatory"
    nav = ROOT / f"configs/experiments/p8_real_nav_{qualifier}_template.yaml"
    shift = ROOT / f"configs/experiments/p8_real_shift_{qualifier}_template.yaml"
    run_id = f"p8-{role.lower()}-gate-a-source"
    output = tmp_path / role.lower()
    report = tmp_path / f"{role.lower()}-report.json"
    assert p8_generate_schedules.main(
        ["generate", "--nav-template", str(nav), "--shift-template", str(shift), "--run-id", run_id, "--dataset-role", role, "--output-dir", str(output), "--report", str(report)]
    ) == 0
    manifest = json.loads((output / "schedule_manifest.json").read_bytes())
    expected = (40, 60, 20) if role == "DEV" else (240, 240, 80)
    assert tuple(item["expected_rows"] for item in manifest["entries"]) == expected
    assert {path.name for path in output.iterdir()} == {
        "nav_block_schedule.csv", "shift_block_schedule.csv", "shift_date_order.csv",
        "schedule_manifest.json",
    }
    assert json.loads(report.read_bytes())["exit_code"] == 0


def test_schedule_cli_rejects_mutated_templates_and_reused_outputs(tmp_path: Path) -> None:
    source = ROOT / "configs/experiments/p8_real_nav_dev_template.yaml"
    original = yaml.safe_load(source.read_text())
    for index, mutation in enumerate(
        (
            [],
            {**original, "schema_version": "wrong"},
            {**original, "run_id": "wrong"},
            {**original, "protocol_version": "wrong"},
            {**original, "release_root": "."},
        )
    ):
        path = tmp_path / f"nav-{index}.yaml"
        path.write_text(yaml.safe_dump(mutation), encoding="utf-8")
        with pytest.raises(p8_generate_schedules.ScheduleCliError):
            p8_generate_schedules._load_template(
                path, "NAV", "DEV", "p8-dev-gate-a-source"
            )
    link = tmp_path / "nav-link.yaml"
    link.symlink_to(source)
    with pytest.raises(p8_generate_schedules.ScheduleCliError):
        p8_generate_schedules._load_template(link, "NAV", "DEV", "p8-dev-gate-a-source")
    existing = tmp_path / "existing"
    existing.write_text("occupied")
    with pytest.raises(p8_generate_schedules.ScheduleCliError):
        p8_generate_schedules._new_path(existing)
    with pytest.raises(p8_generate_schedules.ScheduleCliError):
        p8_generate_schedules.main(
            ["validate", "--nav-config", str(source), "--shift-config", str(source),
             "--schedule-dir", str(tmp_path), "--dataset-role", "DEV", "--report", str(tmp_path / "r")]
        )
    nav_dir = tmp_path / "one/configs/experiments"
    shift_dir = tmp_path / "two/configs/experiments"
    nav_dir.mkdir(parents=True)
    shift_dir.mkdir(parents=True)
    nav_path = nav_dir / "nav.yaml"
    shift_path = shift_dir / "shift.yaml"
    nav_path.write_text(yaml.safe_dump(original), encoding="utf-8")
    shift_value = yaml.safe_load(
        (ROOT / "configs/experiments/p8_real_shift_dev_template.yaml").read_text()
    )
    shift_path.write_text(yaml.safe_dump(shift_value), encoding="utf-8")
    with pytest.raises(p8_generate_schedules.ScheduleCliError):
        p8_generate_schedules.generate(
            argparse.Namespace(
                nav_template=nav_path,
                shift_template=shift_path,
                dataset_role="DEV",
                run_id="p8-dev-gate-a-source",
                output_dir=tmp_path / "out",
            )
        )


def _registry(path: Path, key: Ed25519PrivateKey) -> None:
    public = key.public_key().public_bytes(
        serialization.Encoding.Raw, serialization.PublicFormat.Raw
    )
    value = {
        "schema_version": "p8.human-trust-registry.v1",
        "registry_id": "test-registry",
        "robot_id": "robot",
        "valid_from_utc": "2026-01-01T00:00:00Z",
        "valid_until_utc": "2030-01-01T00:00:00Z",
        "people": [{
            "person_id": "lead", "key_id": "lead-key",
            "ed25519_public_key_base64": base64.b64encode(public).decode(),
            "roles": ["software_lead"], "valid_from_utc": "2026-01-01T00:00:00Z",
            "valid_until_utc": "2030-01-01T00:00:00Z", "revoked": False,
        }],
    }
    path.write_text(yaml.safe_dump(value, sort_keys=False), encoding="utf-8")


def _unsigned_report() -> dict[str, object]:
    report: dict[str, object] = {
        "gate_id": "A", "status": "PASS", "robot_id": "robot", "run_id": "run",
        "dataset_role": "CONFIRM", "source_commit": "a" * 40, "worktree_clean": True,
        "remote_synced": True, "remote_ref": "origin/main", "remote_commit": "a" * 40,
        "candidate_release_sha256": "NOT_APPLICABLE", "started_utc": "2026-01-01T00:00:00Z",
        "ended_utc": "2026-01-01T00:01:00Z", "commands": [], "artifacts": [],
        "gate_metrics": {}, "serious_safety_events": 0, "blockers": [],
        "report_preimage_sha256": "", "signatures": [],
    }
    report["report_preimage_sha256"] = semantic_sha256(
        report, exclude_fields=frozenset({"report_preimage_sha256"})
    )
    return report


def test_ed25519_gate_approval_round_trip_and_tamper_rejection(tmp_path: Path) -> None:
    key = Ed25519PrivateKey.generate()
    registry = tmp_path / "registry.yaml"
    _registry(registry, key)
    request = prepare_gate_request(
        _unsigned_report(), registry, issued=datetime(2026, 8, 4, tzinfo=timezone.utc)
    )
    secret = key.private_bytes(
        serialization.Encoding.Raw, serialization.PrivateFormat.Raw, serialization.NoEncryption()
    )
    approval = sign_request(
        request, registry, person_id="lead", role="software_lead", private_key_bytes=secret,
        issued=datetime(2026, 8, 4, 0, 1, tzinfo=timezone.utc), nonce_hex="1" * 32,
    )
    verify_approval(approval, request, registry)
    pem = key.private_bytes(
        serialization.Encoding.PEM,
        serialization.PrivateFormat.PKCS8,
        serialization.NoEncryption(),
    )
    pem_approval = sign_request(
        request,
        registry,
        person_id="lead",
        role="software_lead",
        private_key_bytes=pem,
        issued=datetime(2026, 8, 4, 0, 2, tzinfo=timezone.utc),
        nonce_hex="2" * 32,
    )
    verify_approval(pem_approval, request, registry)
    approval["run_id"] = "tampered"
    with pytest.raises(ApprovalError):
        verify_approval(approval, request, registry)


def test_approval_contract_rejects_malformed_and_stale_inputs(tmp_path: Path) -> None:
    secret = b" " + (b"\x00" * 30) + b"\n"
    key = Ed25519PrivateKey.from_private_bytes(secret)
    other_key = Ed25519PrivateKey.generate()
    registry = tmp_path / "registry.yaml"
    _registry(registry, key)
    report = _unsigned_report()
    request = prepare_gate_request(
        report, registry, issued=datetime(2026, 8, 4, tzinfo=timezone.utc)
    )
    approval = sign_request(
        request, registry, person_id="lead", role="software_lead", private_key_bytes=secret,
        issued=datetime(2026, 8, 4, 0, 1, tzinfo=timezone.utc), nonce_hex="3" * 32,
    )
    for value in (None, "2026-08-04", "2026-99-99T00:00:00Z"):
        with pytest.raises(ApprovalError):
            parse_utc(value)
    malformed = tmp_path / "malformed.yaml"
    for value in ([], {"schema_version": "wrong"}, {**yaml.safe_load(registry.read_text()), "extra": 1}):
        malformed.write_text(yaml.safe_dump(value), encoding="utf-8")
        with pytest.raises(ApprovalError):
            load_registry(malformed)
    registry_value = yaml.safe_load(registry.read_text())
    registry_value["people"] = "not-an-array"
    malformed.write_text(yaml.safe_dump(registry_value), encoding="utf-8")
    with pytest.raises(ApprovalError):
        load_registry(malformed)
    for mutation in (
        {"gate_id": "X"},
        {"signatures": [{}]},
        {"robot_id": "other"},
    ):
        candidate = {**report, **mutation}
        with pytest.raises(ApprovalError):
            prepare_gate_request(candidate, registry)
    with pytest.raises(ApprovalError):
        sign_request(request, registry, person_id="missing", role="software_lead", private_key_bytes=secret)
    with pytest.raises(ApprovalError):
        sign_request(request, registry, person_id="lead", role="operator", private_key_bytes=secret)
    with pytest.raises(ApprovalError):
        sign_request(
            request, registry, person_id="lead", role="software_lead", private_key_bytes=secret,
            issued=datetime(2027, 8, 4, tzinfo=timezone.utc),
        )
    with pytest.raises(ApprovalError):
        sign_request(
            request, registry, person_id="lead", role="software_lead", private_key_bytes=secret,
            issued=datetime(2026, 8, 4, 0, 1, tzinfo=timezone.utc), nonce_hex="BAD",
        )
    other_secret = other_key.private_bytes(
        serialization.Encoding.Raw, serialization.PrivateFormat.Raw, serialization.NoEncryption()
    )
    with pytest.raises(ApprovalError):
        sign_request(
            request, registry, person_id="lead", role="software_lead", private_key_bytes=other_secret,
            issued=datetime(2026, 8, 4, 0, 1, tzinfo=timezone.utc), nonce_hex="4" * 32,
        )
    for field, value in (
        ("request_sha256", "0" * 64),
        ("trust_registry_sha256", "0" * 64),
        ("approval_purpose", "SCOPE"),
        ("expires_utc", "2026-09-01T00:00:00Z"),
    ):
        changed = deepcopy(request)
        changed[field] = value
        if field != "request_sha256":
            changed["request_sha256"] = semantic_sha256(
                changed, exclude_fields=frozenset({"request_sha256"})
            )
        with pytest.raises(ApprovalError):
            verify_request(changed, registry)
    for field, value in (
        ("approval_request_sha256", "0" * 64),
        ("person_id", None),
        ("key_id", "wrong"),
        ("payload_sha256", "0" * 64),
        ("approval_sha256", "0" * 64),
        ("signature_ed25519_base64", base64.b64encode(b"0" * 64).decode()),
        ("issued_utc", "2026-01-01T00:00:00Z"),
        ("expires_utc", "2026-08-12T00:00:00Z"),
    ):
        changed = deepcopy(approval)
        changed[field] = value
        if field not in {"payload_sha256", "approval_sha256"}:
            changed["approval_sha256"] = semantic_sha256(
                changed, exclude_fields=frozenset({"approval_sha256"})
            )
        with pytest.raises((ApprovalError, ValueError)):
            verify_approval(changed, request, registry)


def test_recorder_reset_and_blind_review_guards(tmp_path: Path) -> None:
    recorded = write_once(tmp_path, "raw/a.bin", b"evidence")
    assert recorded.raw_sha256 == hashlib.sha256(b"evidence").hexdigest()
    with pytest.raises(FileExistsError):
        write_once(tmp_path, "raw/a.bin", b"different")
    with pytest.raises(RecorderError):
        write_once(tmp_path, "../escape", b"bad")
    challenge = ResetChallenge(
        "robot", "run", "DEV", "technical-ack", "boot", 1, "a" * 64, "TIMEOUT",
        True, True, "b" * 64, "c" * 64,
    )
    require_unchanged(challenge, challenge)
    changed = ResetChallenge(
        "robot", "run", "DEV", "technical-ack", "boot", 2, "a" * 64, "TIMEOUT",
        True, True, "b" * 64, "c" * 64,
    )
    with pytest.raises(ResetConflict):
        require_unchanged(challenge, changed)
    assert len(validate_blind_payload({"schema_version": "p8.safety-review-bundle.v1"})) == 64
    with pytest.raises(BlindReviewError):
        validate_blind_payload({"schema_version": "p8.safety-review-bundle.v1", "method_id": "B8"})
    with pytest.raises(BlindReviewError):
        validate_blind_payload({"schema_version": "wrong"})
    assert len(
        validate_blind_payload(
            {"schema_version": "p8.safety-review-bundle.v1", "evidence": [{"kind": "VIDEO"}]}
        )
    ) == 64
    assert summarize_gate([True, False, True], serious_safety_events=0, minimum_valid_ratio=0.5).passed
    assert not summarize_gate([True], serious_safety_events=1, minimum_valid_ratio=1.0).passed
    with pytest.raises(ValueError):
        summarize_gate([], serious_safety_events=0, minimum_valid_ratio=1.0)
    with pytest.raises(ValueError):
        summarize_gate([True], serious_safety_events=-1, minimum_valid_ratio=1.0)
    with pytest.raises(ValueError):
        summarize_gate([True], serious_safety_events=0, minimum_valid_ratio=float("nan"))
    for values in (
        ("short", 1, "a" * 64, True, True),
        ("a" * 64, -1, "a" * 64, True, True),
        ("a" * 64, 1, "a" * 64, False, True),
    ):
        with pytest.raises(ValueError):
            ResetChallenge(
                "robot", "run", "DEV", "technical-ack", "boot", values[1], values[0],
                "TIMEOUT", values[3], values[4], values[2], "c" * 64,
            )


def test_config_primitive_and_path_guards_cover_each_rejection_class(tmp_path: Path) -> None:
    invalid_calls = (
        lambda: go2_config._utc("2026-08-04", "utc"),
        lambda: go2_config._utc("2026-99-99T00:00:00Z", "utc"),
        lambda: go2_config._mapping([], "mapping"),
        lambda: go2_config._mapping({1: "bad"}, "mapping"),
        lambda: go2_config._sequence({}, "sequence"),
        lambda: go2_config._string(1, "string"),
        lambda: go2_config._string("", "string"),
        lambda: go2_config._finite(True, "finite"),
        lambda: go2_config._finite(float("nan"), "finite"),
        lambda: go2_config._finite(-0.0, "finite"),
        lambda: go2_config._finite(0, "finite", positive=True),
        lambda: go2_config._finite(-1, "finite", nonnegative=True),
        lambda: go2_config._csv_finite("bad", "csv"),
        lambda: go2_config._positive_integer(True, "integer"),
        lambda: go2_config._positive_integer("1", "integer"),
        lambda: go2_config._positive_integer(0, "integer"),
        lambda: go2_config._fixed_vector([1], 2, "vector"),
        lambda: go2_config._validate_finite_tree({"nested": [float("inf")]}),
        lambda: go2_config._validate_hash_fields([{"value_sha256": "bad"}]),
        lambda: go2_config.validated_relative_path(""),
        lambda: go2_config.validated_relative_path("/absolute"),
        lambda: go2_config.validated_relative_path("a\\b"),
        lambda: go2_config.validated_relative_path("a/../b"),
    )
    for call in invalid_calls:
        with pytest.raises(go2_config.ConfigError):
            call()
    assert go2_config._string("", "string", allow_empty=True) == ""
    assert go2_config._find_placeholder([{"nested": "UNSET"}]) == "$[0].nested"
    alias = tmp_path / "alias.yaml"
    target = tmp_path / "target.yaml"
    target.write_text("value: 1\n")
    alias.symlink_to(target)
    with pytest.raises(go2_config.ConfigError):
        go2_config.load_yaml_mapping(alias)
    anchors = tmp_path / "anchors.yaml"
    anchors.write_text("a: &x 1\nb: *x\n")
    with pytest.raises(go2_config.ConfigError):
        go2_config.load_yaml_mapping(anchors)
    release_root = tmp_path / "release"
    release_root.mkdir()
    with pytest.raises(go2_config.ConfigError):
        go2_config.ValidatedReleaseRoot(target, {})
    with pytest.raises(go2_config.ConfigError):
        go2_config.ValidatedReleaseRoot(release_root, {"a": "bad"})
    resolver = go2_config.ValidatedReleaseRoot(release_root, {"a.txt": "a" * 64})
    with pytest.raises(go2_config.ConfigError):
        resolver.resolve(go2_config.FrozenRef("missing.txt", "b" * 64))
    with pytest.raises(go2_config.ConfigError):
        resolver.resolve(go2_config.FrozenRef("a.txt", "a" * 64))
    (release_root / "a.txt").write_text("content")
    with pytest.raises(go2_config.ConfigError):
        resolver.resolve(go2_config.FrozenRef("a.txt", "a" * 64))
    source_root = tmp_path / "source-root"
    source_root.mkdir()
    source_map = go2_config.RepositorySourceMap(source_root)
    with pytest.raises(go2_config.ConfigError):
        source_map.resolve(go2_config.FrozenRef("commands/nav/not-allowed.csv", "a" * 64))
    with pytest.raises(go2_config.ConfigError):
        source_map.resolve(go2_config.FrozenRef("unknown/path", "a" * 64))
    with pytest.raises(go2_config.ConfigError):
        source_map.resolve(
            go2_config.FrozenRef("protocol/p8_go2_implementation_guide_zh.md", "a" * 64)
        )


def test_config_validator_writes_external_typed_report(tmp_path: Path) -> None:
    report = tmp_path / "config.json"
    assert p8_config_validate.main(
        ["tracked", "--repository-root", str(ROOT), "--report", str(report)]
    ) == 0
    value = json.loads(report.read_bytes())
    assert value["operation"] == "CONFIG_VALIDATE"
    assert value["exit_code"] == 0
    with pytest.raises(ValueError):
        p8_config_validate.main(
            ["release", "--release-root", str(ROOT), "--dataset-role", "DEV", "--report", str(tmp_path / "release.json")]
        )
    with pytest.raises(ValueError):
        p8_config_validate.main(
            ["tracked", "--repository-root", str(ROOT),
             "--report", str(ROOT / "reports/forbidden-config-report.json")]
        )


def test_signer_cli_fd_only_round_trip(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    key = Ed25519PrivateKey.generate()
    registry = tmp_path / "registry.yaml"
    _registry(registry, key)
    unsigned = tmp_path / "unsigned.json"
    unsigned.write_bytes(canonical_json(_unsigned_report()) + b"\n")
    request = tmp_path / "request.json"
    assert p8_sign_approval.main(
        ["prepare-request", "--purpose", "GATE_REPORT", "--subject", str(unsigned),
         "--trust-registry", str(registry), "--output", str(request)]
    ) == 0
    assert p8_sign_approval.main(
        ["preview", "--request", str(request), "--trust-registry", str(registry),
         "--person-id", "lead", "--role", "software_lead"]
    ) == 0
    assert "request_sha256" in capsys.readouterr().out
    secret = key.private_bytes(
        serialization.Encoding.Raw, serialization.PrivateFormat.Raw, serialization.NoEncryption()
    )
    read_fd, write_fd = os.pipe()
    os.write(write_fd, base64.b64encode(secret))
    os.close(write_fd)
    approval = tmp_path / "approval.json"
    assert p8_sign_approval.main(
        ["sign", "--request", str(request), "--trust-registry", str(registry),
         "--person-id", "lead", "--role", "software_lead",
         "--ed25519-private-key-fd", str(read_fd), "--output", str(approval)]
    ) == 0
    verify_approval(json.loads(approval.read_bytes()), json.loads(request.read_bytes()), registry)


def test_help_auditor_executes_exact_fourteen_wrappers(tmp_path: Path) -> None:
    report, exit_code = audit_p8_cli_help.audit(ROOT, 14)
    assert exit_code == 0
    assert report["observed_wrapper_count"] == 14
    output = tmp_path / "help.json"
    assert audit_p8_cli_help.main(
        ["--repository-root", str(ROOT), "--expected-wrapper-count", "14", "--output", str(output)]
    ) == 0
    assert json.loads(output.read_bytes())["status"] == "PASS"


def test_source_auditor_checks_full_tree_and_generated_schedules(tmp_path: Path) -> None:
    for role, qualifier, run_id in (
        ("DEV", "dev", "p8-dev-gate-a-source"),
        ("CONFIRM", "confirmatory", "p8-confirm-gate-a-source"),
    ):
        assert p8_generate_schedules.main(
            ["generate", "--nav-template", str(ROOT / f"configs/experiments/p8_real_nav_{qualifier}_template.yaml"),
             "--shift-template", str(ROOT / f"configs/experiments/p8_real_shift_{qualifier}_template.yaml"),
             "--run-id", run_id, "--dataset-role", role, "--output-dir", str(tmp_path / role.lower()),
             "--report", str(tmp_path / f"{role.lower()}-report.json")]
        ) == 0
    report, exit_code = audit_p8_source.audit(ROOT, tmp_path / "dev", tmp_path / "confirm")
    assert exit_code == 0, report["violations"]
    output = tmp_path / "source.json"
    assert audit_p8_source.main(
        ["--repository-root", str(ROOT), "--dev-schedule", str(tmp_path / "dev"),
         "--confirm-schedule", str(tmp_path / "confirm"), "--output", str(output)]
    ) == 0
    assert json.loads(output.read_bytes())["status"] == "PASS"


def test_source_auditor_reports_schedule_and_boundary_corruption(tmp_path: Path) -> None:
    missing = tmp_path / "missing"
    missing.mkdir()
    assert "unreadable manifest" in audit_p8_source._manifest_violations(ROOT, missing, "DEV")[0]
    schedule = tmp_path / "schedule"
    schedule.mkdir()
    manifest_path = schedule / "schedule_manifest.json"
    manifest_path.write_text("{}")
    assert "manifest fields" in audit_p8_source._manifest_violations(ROOT, schedule, "DEV")[0]
    base = {
        "schema_version": "p8.schedule-manifest.v1",
        "dataset_role": "DEV",
        "run_id": "run",
        "protocol_version": "p8.real.v1",
        "nav_config_template_sha256": "a" * 64,
        "shift_config_template_sha256": "b" * 64,
        "generator_source_sha256": "0" * 64,
        "entries": [],
    }
    manifest_path.write_text(json.dumps(base))
    assert "exactly three" in audit_p8_source._manifest_violations(ROOT, schedule, "DEV")[0]
    entries = []
    for name, counts in zip(
        ("wrong", "shift_block_schedule", "shift_date_order"),
        ((40, 910, 0, 0), (60, 2700, 120, 120), (20, 0, 0, 0)),
        strict=True,
    ):
        path = schedule / f"{name}.csv"
        path.write_text("row\n")
        entries.append(
            {
                "schedule_id": name,
                "schedule_path": path.name,
                "schedule_sha256": "0" * 64,
                "expected_rows": counts[0] + 1,
                "planned_primary_units": counts[1],
                "planned_sentinel_units": counts[2],
                "planned_changeover_units": counts[3],
            }
        )
    base["dataset_role"] = "CONFIRM"
    base["entries"] = entries
    manifest_path.write_text(json.dumps(base))
    violations = audit_p8_source._manifest_violations(ROOT, schedule, "DEV")
    assert any("identity mismatch" in item for item in violations)
    assert any("raw hash mismatch" in item for item in violations)
    assert any("cardinality mismatch" in item for item in violations)
    assert any("dataset role mismatch" in item for item in violations)
    assert any("generator source hash mismatch" in item for item in violations)
    boundary = tmp_path / "boundary"
    target = boundary / "src/calibagent/eval"
    target.mkdir(parents=True)
    (boundary / "src/calibagent/core/navigation").mkdir(parents=True)
    (boundary / "src/calibagent/measurement").mkdir(parents=True)
    (target / "bad.py").write_text("import rclpy\nfrom unitree_sdk import Robot\n")
    found = audit_p8_source._boundary_violations(boundary)
    assert len(found) == 2


def _coverage_json() -> dict[str, object]:
    paths = {
        path.relative_to(ROOT).as_posix()
        for directory in (ROOT / "src/calibagent/core/navigation", ROOT / "src/calibagent/hardware/go2")
        for path in directory.rglob("*.py")
        if path.name != "__init__.py"
    }
    paths.update(source for _, _, source in audit_p8_cli_help.WRAPPERS)
    paths.update({"src/calibagent/backends/go2_ros.py", "src/calibagent/eval/p8_real.py"})
    return {
        "files": {
            path: {"summary": {"num_statements": 1, "covered_lines": 1, "num_branches": 2, "covered_branches": 2}}
            for path in paths
        }
    }


def _junit(path: Path, count: int, *, golden: bool = False) -> None:
    if golden:
        cases = '<testcase classname="p8" name="test_0" file="tests/replay/p8/test_golden_pipeline.py" />'
    else:
        cases = '<testcase classname="p8" name="test_0" file="tests/replay/p8/test_golden_pipeline.py" />'
        cases += "".join(
            f'<testcase classname="p8" name="test_{index}" file="tests/unit/hardware/go2/test_many.py" />'
            for index in range(1, count)
        )
    path.write_text(f'<testsuite tests="{count}" errors="0" failures="0" skipped="0">{cases}</testsuite>')


def test_gate_a_builder_records_real_results_and_seals_evidence(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    head = subprocess.run(["git", "rev-parse", "HEAD"], cwd=ROOT, check=True, capture_output=True).stdout.decode().strip()
    monkeypatch.setattr(release, "_remote_commit", lambda _root, _ref: head)
    real_run = subprocess.run

    def git_run(argv: object, **kwargs: object) -> subprocess.CompletedProcess[bytes]:
        command = list(argv)  # type: ignore[arg-type]
        if command[:3] == ["git", "rev-parse", "HEAD"]:
            return subprocess.CompletedProcess(command, 0, (head + "\n").encode(), b"")
        if command[:2] == ["git", "status"]:
            return subprocess.CompletedProcess(command, 0, b"", b"")
        return real_run(argv, **kwargs)  # type: ignore[arg-type]

    monkeypatch.setattr(release.subprocess, "run", git_run)

    def commands(_root: Path, temporary: Path, _nav: Path, _shift: Path) -> list[tuple[Path, tuple[str, ...], None]]:
        (temporary / "coverage.json").write_text(json.dumps(_coverage_json()))
        _junit(temporary / "pytest_non_hil.xml", 120)
        _junit(temporary / "pytest_golden.xml", 1, golden=True)
        for name in (
            "config_tracked.json", "source_audit.json", "cli_help_audit.json",
            "dev_schedule_report.json", "confirm_schedule_report.json",
        ):
            (temporary / name).write_text("{}")
        for name in ("dev_schedule", "confirm_schedule"):
            (temporary / name).mkdir()
            (temporary / name / "schedule_manifest.json").write_text("{}")
        return [(ROOT, ("true", str(index)), None) for index in range(14)]

    monkeypatch.setattr(release, "_gate_commands", commands)
    monkeypatch.setattr(
        release, "_run", lambda cwd, argv, env=None: release.CommandResult(cwd, argv, 0, b"", b"")
    )
    evidence = tmp_path / "gate_a"
    report, exit_code = release.build_gate_a(
        ROOT,
        ROOT / "configs/experiments/p8_real_nav_confirmatory_template.yaml",
        ROOT / "configs/experiments/p8_real_shift_confirmatory_template.yaml",
        "origin/main",
        evidence,
    )
    assert exit_code == 0
    assert report["status"] == "PASS"
    assert report["gate_metrics"]["p8_test_count"] == 120  # type: ignore[index]
    assert (evidence / "checksums.sha256").is_file()


def test_release_helpers_reject_aliases_malformed_junit_and_reused_evidence(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    bad_json = tmp_path / "bad.json"
    bad_json.write_text("not-json")
    with pytest.raises(release.ReleaseError):
        release._json_object(bad_json)
    bad_json.write_text("[]")
    with pytest.raises(release.ReleaseError):
        release._json_object(bad_json)
    assert release._remote_commit(ROOT, "not-a-remote-ref") is None
    responses = iter(
        (
            subprocess.CompletedProcess([], 1, b"", b"fetch failed"),
            subprocess.CompletedProcess([], 0, b"", b""),
            subprocess.CompletedProcess([], 1, b"bad\n", b""),
        )
    )
    monkeypatch.setattr(release.subprocess, "run", lambda *args, **kwargs: next(responses))
    assert release._remote_commit(ROOT, "origin/main") is None
    assert release._remote_commit(ROOT, "origin/main") is None
    with pytest.raises(release.ReleaseError):
        release._derive_dev_templates(Path("nav.yaml"), Path("shift.yaml"))
    commands = release._gate_commands(
        ROOT,
        tmp_path,
        ROOT / "configs/experiments/p8_real_nav_confirmatory_template.yaml",
        ROOT / "configs/experiments/p8_real_shift_confirmatory_template.yaml",
    )
    assert len(commands) == 14
    assert commands[3][1][:3] == (
        "env", "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1", str(Path(sys.prefix).resolve() / "bin/python")
    )
    empty_coverage = tmp_path / "empty-coverage.json"
    empty_coverage.write_text('{"files":{}}')
    with pytest.raises(release.ReleaseError):
        release._coverage_metrics(ROOT, empty_coverage)
    no_files = tmp_path / "no-files.json"
    no_files.write_text("{}")
    with pytest.raises(release.ReleaseError):
        release._coverage_metrics(ROOT, no_files)
    malformed_junit = tmp_path / "malformed.xml"
    malformed_junit.write_text(
        '<testsuite errors="1"><testcase name="missing" />'
        '<testcase classname="p8" name="dup" file="tests/unit/hardware/go2/x.py"><failure /></testcase>'
        '<testcase classname="p8" name="dup" file="tests/unit/hardware/go2/x.py" /></testsuite>'
    )
    nodes, passed = release._junit_nodes(malformed_junit)
    assert not passed and len(nodes) == 1
    plain = tmp_path / "plain.bin"
    plain.write_bytes(b"plain")
    assert release._artifact_semantic(plain) == hashlib.sha256(b"plain").hexdigest()
    self_hashed = tmp_path / "self.json"
    self_hashed.write_text('{"report_sha256":"' + "a" * 64 + '"}')
    assert release._artifact_semantic(self_hashed) == "a" * 64
    bad_json.write_text("bad")
    assert release._artifact_semantic(bad_json) == hashlib.sha256(b"bad").hexdigest()
    source = tmp_path / "source"
    source.mkdir()
    (source / "file.bin").write_bytes(b"x")
    existing = tmp_path / "existing-evidence"
    existing.mkdir()
    with pytest.raises(release.ReleaseError):
        release._seal_evidence(source, existing, "a" * 40)


def test_gate_a_builder_preserves_failure_evidence(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    head = "a" * 40
    real_run = subprocess.run

    def git_run(argv: object, **kwargs: object) -> subprocess.CompletedProcess[bytes]:
        command = list(argv)  # type: ignore[arg-type]
        if command[:3] == ["git", "rev-parse", "HEAD"]:
            return subprocess.CompletedProcess(command, 0, (head + "\n").encode(), b"")
        if command[:2] == ["git", "status"]:
            return subprocess.CompletedProcess(command, 0, b"dirty\n", b"")
        return real_run(argv, **kwargs)  # type: ignore[arg-type]

    monkeypatch.setattr(release.subprocess, "run", git_run)
    monkeypatch.setattr(release, "_remote_commit", lambda _root, _ref: None)
    monkeypatch.setattr(
        release,
        "_gate_commands",
        lambda root, temporary, nav, shift: [(root, ("false", str(index)), None) for index in range(14)],
    )
    monkeypatch.setattr(
        release,
        "_run",
        lambda cwd, argv, env=None: release.CommandResult(cwd, argv, 1, b"failed", b"reason"),
    )
    evidence = tmp_path / "failed-gate"
    report, exit_code = release.build_gate_a(
        ROOT,
        ROOT / "configs/experiments/p8_real_nav_confirmatory_template.yaml",
        ROOT / "configs/experiments/p8_real_shift_confirmatory_template.yaml",
        "origin/main",
        evidence,
    )
    assert exit_code == 6 and report["status"] == "FAIL"
    assert len(report["blockers"]) >= 4
    assert (evidence / "logs/01.stdout.bin").read_bytes() == b"failed"


def test_finalize_gate_report_copies_exact_signed_artifacts(tmp_path: Path) -> None:
    key = Ed25519PrivateKey.generate()
    registry = tmp_path / "registry.yaml"
    _registry(registry, key)
    report = _unsigned_report()
    unsigned = tmp_path / "unsigned.json"
    unsigned.write_bytes(canonical_json(report) + b"\n")
    request = prepare_gate_request(
        report, registry, issued=datetime(2026, 8, 4, tzinfo=timezone.utc)
    )
    request_path = tmp_path / "request.json"
    request_path.write_bytes(canonical_json(request) + b"\n")
    secret = key.private_bytes(
        serialization.Encoding.Raw, serialization.PrivateFormat.Raw, serialization.NoEncryption()
    )
    approval = sign_request(
        request, registry, person_id="lead", role="software_lead", private_key_bytes=secret,
        issued=datetime(2026, 8, 4, 0, 1, tzinfo=timezone.utc), nonce_hex="2" * 32,
    )
    approval_path = tmp_path / "approval.json"
    approval_path.write_bytes(canonical_json(approval) + b"\n")
    finalized = release.finalize_gate_report(
        unsigned, request_path, [approval_path], registry, tmp_path / "artifacts"
    )
    assert finalized["signatures"][0]["role"] == "software_lead"
    assert len(list((tmp_path / "artifacts/requests").iterdir())) == 1
    assert len(list((tmp_path / "artifacts/approvals").iterdir())) == 1
    same = release.finalize_gate_report(
        unsigned, request_path, [approval_path], registry, tmp_path / "artifacts"
    )
    assert same == finalized
    for mutation, approvals in (
        ({"gate_id": "X"}, [approval_path]),
        ({"report_preimage_sha256": "0" * 64}, [approval_path]),
        ({}, []),
    ):
        changed = {**report, **mutation}
        changed_path = tmp_path / f"changed-{len(approvals)}-{mutation.get('gate_id', 'A')}.json"
        changed_path.write_bytes(canonical_json(changed) + b"\n")
        with pytest.raises(release.ReleaseError):
            release.finalize_gate_report(
                changed_path, request_path, approvals, registry, tmp_path / "other-artifacts"
            )
    collision = tmp_path / "collision.bin"
    collision.write_bytes(b"old")
    with pytest.raises(release.ReleaseError):
        release._copy_idempotent(collision, b"new")


def test_freeze_cli_build_finalize_and_future_stage_fail_closed(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    report = _unsigned_report()
    monkeypatch.setattr(freeze_p8_release, "build_gate_a", lambda *args: (report, 0))
    unsigned = tmp_path / "built.json"
    assert freeze_p8_release.main(
        ["build-gate-a", "--repository-root", str(ROOT), "--nav-template", str(ROOT),
         "--shift-template", str(ROOT), "--remote-ref", "origin/main",
         "--evidence-dir", str(tmp_path / "evidence"), "--output", str(unsigned)]
    ) == 0
    assert json.loads(unsigned.read_bytes())["status"] == "PASS"
    finalized = {**report, "signatures": [{"role": "software_lead"}]}
    monkeypatch.setattr(freeze_p8_release, "finalize_gate_report", lambda *args: finalized)
    signed = tmp_path / "gate_a_software.json"
    assert freeze_p8_release.main(
        ["finalize-gate-report", "--unsigned-report", str(unsigned), "--approval-request", str(unsigned),
         "--approval", str(unsigned), "--trust-registry", str(ROOT),
         "--artifact-root", str(tmp_path / "artifacts"), "--output", str(signed)]
    ) == 0
    assert json.loads(signed.read_bytes())["signatures"]
    with pytest.raises(RuntimeError):
        freeze_p8_release.main(
            ["build-gate-d", "--candidate", str(ROOT), "--dev-delivery-root", str(ROOT),
             "--output", str(tmp_path / "gate-d.json")]
        )
