from __future__ import annotations

import base64
import hashlib
import json
import os
import subprocess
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
from calibagent.hardware.go2 import release
from calibagent.hardware.go2.canonical import canonical_json, semantic_sha256
from calibagent.hardware.go2.operator_gate import (
    ApprovalError,
    prepare_gate_request,
    sign_request,
    verify_approval,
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
    approval["run_id"] = "tampered"
    with pytest.raises(ApprovalError):
        verify_approval(approval, request, registry)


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
    assert summarize_gate([True, False, True], serious_safety_events=0, minimum_valid_ratio=0.5).passed
    assert not summarize_gate([True], serious_safety_events=1, minimum_valid_ratio=1.0).passed
    with pytest.raises(ValueError):
        summarize_gate([], serious_safety_events=0, minimum_valid_ratio=1.0)
    with pytest.raises(ValueError):
        summarize_gate([True], serious_safety_events=-1, minimum_valid_ratio=1.0)
    with pytest.raises(ValueError):
        summarize_gate([True], serious_safety_events=0, minimum_valid_ratio=float("nan"))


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
