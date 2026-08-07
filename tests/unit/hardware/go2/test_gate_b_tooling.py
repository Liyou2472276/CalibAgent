from __future__ import annotations

import hashlib
import json
import subprocess
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest

from calibagent.cli import p8_generate_schedules, p8_preflight
from calibagent.hardware.go2 import integration_stage as integration
from calibagent.hardware.go2 import release
from calibagent.hardware.go2 import static_preflight as static
from calibagent.hardware.go2.canonical import semantic_sha256
from calibagent.hardware.go2.config import FrozenRef

ROOT = Path(__file__).resolve().parents[4]
FIXED_TIME = datetime(2026, 8, 7, 8, 0, tzinfo=timezone.utc)
COMMIT = "a" * 40
DIGEST = "sha256:" + "b" * 64


def _raw(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _item(root: Path, relative: str) -> dict[str, object]:
    raw = (root / relative).read_bytes()
    return {
        "relative_path": relative,
        "raw_sha256": hashlib.sha256(raw).hexdigest(),
        "size_bytes": len(raw),
    }


def _materialization(
    role: str, protocol: str, relative: str, digest: str, schedule_digest: str
) -> dict[str, str]:
    return {
        "dataset_role": role,
        "protocol": protocol,
        "template_path": f"configs/experiments/{protocol.lower()}-{role.lower()}.yaml",
        "template_raw_sha256": "c" * 64,
        "materialized_path": relative,
        "materialized_raw_sha256": digest,
        "schedule_manifest_raw_sha256": schedule_digest,
    }


def _stage(tmp_path: Path) -> tuple[Path, Path, Path]:
    root = tmp_path / "stage"
    configs = root / "views/CONFIRM/configs"
    schedules = root / "views/CONFIRM/schedules"
    configs.mkdir(parents=True)
    schedules.mkdir(parents=True)
    nav = configs / "p8_real_nav_confirmatory.yaml"
    shift = configs / "p8_real_shift_confirmatory.yaml"
    nav.write_text("protocol: NAV\n", encoding="utf-8")
    shift.write_text("protocol: SHIFT\n", encoding="utf-8")
    schedule = schedules / "schedule_manifest.json"
    schedule.write_text(
        json.dumps(
            {
                "schema_version": "p8.schedule-manifest.v1",
                "dataset_role": "CONFIRM",
                "run_id": "confirm-run",
            },
            separators=(",", ":"),
        ),
        encoding="utf-8",
    )
    relative_paths = (
        "views/CONFIRM/configs/p8_real_nav_confirmatory.yaml",
        "views/CONFIRM/configs/p8_real_shift_confirmatory.yaml",
        "views/CONFIRM/schedules/schedule_manifest.json",
    )
    runtime = [_item(root, relative) for relative in relative_paths]
    runtime_subset = semantic_sha256(runtime)
    schedule_digest = _raw(schedule)
    materializations = [
        _materialization(
            "DEV",
            "NAV",
            "views/DEV/configs/p8_real_nav_dev.yaml",
            "d" * 64,
            "e" * 64,
        ),
        _materialization(
            "DEV",
            "SHIFT",
            "views/DEV/configs/p8_real_shift_dev.yaml",
            "f" * 64,
            "e" * 64,
        ),
        _materialization("CONFIRM", "NAV", relative_paths[0], _raw(nav), schedule_digest),
        _materialization("CONFIRM", "SHIFT", relative_paths[1], _raw(shift), schedule_digest),
    ]
    manifest: dict[str, Any] = {
        "schema_version": "p8.integration-stage.v1",
        "stage_id": f"P8-STAGE-{runtime_subset[:16]}",
        "dataset_role": "CONFIRM",
        "robot_id": "go2-test",
        "run_id": "confirm-run",
        "dev_run_id": "dev-run",
        "source_commit": COMMIT,
        "remote_ref": "origin/test",
        "remote_commit": COMMIT,
        "container_image_digest": DIGEST,
        "gate_a_path": "common/test_reports/p8_gates/gate_a_software.json",
        "gate_a_sha256": "1" * 64,
        "runtime_paths": runtime,
        "config_materializations": materializations,
        "dev_schedule_manifest_path": "views/DEV/schedules/schedule_manifest.json",
        "dev_schedule_manifest_sha256": "e" * 64,
        "confirm_schedule_manifest_path": ("views/CONFIRM/schedules/schedule_manifest.json"),
        "confirm_schedule_manifest_sha256": schedule_digest,
        "analysis_plan_template_path": ("common/protocol/analysis_plan_template.yaml"),
        "analysis_plan_template_sha256": "2" * 64,
        "runtime_subset_sha256": runtime_subset,
        "created_utc": "2026-08-07T08:00:00Z",
        "stage_manifest_sha256": "",
    }
    manifest["stage_manifest_sha256"] = semantic_sha256(
        manifest, exclude_fields=frozenset({"stage_manifest_sha256"})
    )
    (root / "integration_stage_manifest.json").write_bytes(
        json.dumps(manifest, sort_keys=True, separators=(",", ":")).encode()
    )
    return root, nav, schedule


def _config(path: Path) -> SimpleNamespace:
    protocol = "NAV" if "nav" in path.name else "SHIFT"
    schedule = path.parent.parent / "schedules/schedule_manifest.json"
    return SimpleNamespace(
        template=False,
        protocol=protocol,
        dataset_role="CONFIRM",
        run_id="confirm-run",
        source_path=path,
        raw_sha256=_raw(path),
        refs={
            "schedule": FrozenRef(
                "schedules/schedule_manifest.json",
                _raw(schedule),
            )
        },
        data={"source_commit": COMMIT, "container_digest": DIGEST},
    )


def _invoke(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    live: static.LiveChecks,
) -> tuple[dict[str, Any], int, Path]:
    root, nav, schedule = _stage(tmp_path)
    output = tmp_path / "output"
    state = tmp_path / "robot-state"
    output.mkdir()
    state.mkdir()
    monkeypatch.setattr(static, "load_experiment_config", _config)
    report, exit_code = static.run_static_preflight(
        config_path=nav,
        schedule_path=schedule,
        release_root=root,
        output_root=output,
        robot_state_root=state.resolve(),
        dataset_role="CONFIRM",
        contact_robot=True,
        live_probe=lambda *_args: live,
        now=lambda: FIXED_TIME,
    )
    return report, exit_code, root


def test_static_preflight_pass_requires_all_live_checks_and_zero(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    report, exit_code, _ = _invoke(
        tmp_path,
        monkeypatch,
        static.LiveChecks(True, True, True, True, True, True, True, True, True, True),
    )
    assert exit_code == 0
    assert report["ready"] is True
    assert report["reason_codes"] == []
    assert report["config_path"] == "configs/p8_real_nav_confirmatory.yaml"
    assert report["schedule_manifest_path"] == "schedules/schedule_manifest.json"
    assert report["nonzero_command_count"] == 0
    assert report["report_sha256"] == semantic_sha256(
        report, exclude_fields=frozenset({"report_sha256"})
    )


def test_static_preflight_missing_live_adapter_fails_closed(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    report, exit_code, _ = _invoke(
        tmp_path,
        monkeypatch,
        static.unavailable_live_probe(Path(), Path(), Path(), Path()),
    )
    assert exit_code == 5
    assert report["ready"] is False
    assert report["contact_robot"] is True
    assert "LIVE_PROBE_NOT_COMMISSIONED" in report["reason_codes"]
    assert report["single_writer_passed"] is False
    assert report["zero_readback_passed"] is False


@pytest.mark.parametrize(
    ("live", "exit_code", "reason"),
    (
        (
            static.LiveChecks(
                True,
                True,
                False,
                True,
                True,
                True,
                True,
                True,
                True,
                True,
            ),
            3,
            "SINGLE_WRITER_NOT_READY",
        ),
        (
            static.LiveChecks(
                True,
                True,
                True,
                True,
                True,
                True,
                True,
                True,
                True,
                True,
                nonzero_command_count=1,
            ),
            3,
            "NONZERO_COMMAND_OBSERVED",
        ),
        (
            static.LiveChecks(
                True,
                True,
                True,
                True,
                False,
                True,
                True,
                True,
                True,
                True,
                reason_codes=("SAFETY_ABORT_LATCHED",),
            ),
            4,
            "SAFETY_ABORT_LATCHED",
        ),
    ),
)
def test_static_preflight_readiness_failures_are_typed(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    live: static.LiveChecks,
    exit_code: int,
    reason: str,
) -> None:
    report, observed, _ = _invoke(tmp_path, monkeypatch, live)
    assert observed == exit_code
    assert reason in report["reason_codes"]
    assert report["ready"] is False


def test_stage_and_invocation_guards_reject_tampering(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root, nav, schedule = _stage(tmp_path)
    output = tmp_path / "output"
    state = tmp_path / "state"
    output.mkdir()
    state.mkdir()
    monkeypatch.setattr(static, "load_experiment_config", _config)
    common = {
        "config_path": nav,
        "schedule_path": schedule,
        "release_root": root,
        "output_root": output,
        "robot_state_root": state.resolve(),
        "dataset_role": "CONFIRM",
        "contact_robot": True,
    }
    with pytest.raises(static.StaticPreflightError, match="requires CONFIRM"):
        static.run_static_preflight(**{**common, "contact_robot": False})
    with pytest.raises(static.StaticPreflightError, match="requires CONFIRM"):
        static.run_static_preflight(**{**common, "dataset_role": "DEV"})
    nav.write_text("tampered\n", encoding="utf-8")
    with pytest.raises(static.StaticPreflightError, match="runtime byte mismatch"):
        static.run_static_preflight(**common)


@pytest.mark.parametrize(
    ("field", "value", "message"),
    (
        ("schema_version", "wrong", "fields/schema"),
        ("dataset_role", "DEV", "role must be CONFIRM"),
        ("source_commit", "short", "not a full commit"),
        ("remote_commit", "b" * 40, "commits differ"),
        ("stage_manifest_sha256", "0" * 64, "self-hash mismatch"),
    ),
)
def test_stage_manifest_identity_is_strict(
    tmp_path: Path, field: str, value: str, message: str
) -> None:
    root, _, _ = _stage(tmp_path)
    path = root / "integration_stage_manifest.json"
    manifest = json.loads(path.read_bytes())
    manifest[field] = value
    if field != "stage_manifest_sha256":
        manifest["stage_manifest_sha256"] = semantic_sha256(
            manifest, exclude_fields=frozenset({"stage_manifest_sha256"})
        )
    path.write_text(json.dumps(manifest), encoding="utf-8")
    with pytest.raises(static.StaticPreflightError, match=message):
        static.load_integration_stage(root)


def test_live_check_record_rejects_invalid_counters_and_reasons() -> None:
    values = (True,) * 10
    with pytest.raises(ValueError, match="negative"):
        static.LiveChecks(*values, nonzero_command_count=-1)
    with pytest.raises(ValueError, match="sorted"):
        static.LiveChecks(*values, reason_codes=("B", "A"))


def test_preflight_cli_writes_new_canonical_report(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    report = {"schema_version": "test"}
    monkeypatch.setattr(
        p8_preflight,
        "run_static_preflight",
        lambda **_kwargs: (report, 5),
    )
    output = tmp_path / "report.json"
    argv = [
        "static-no-motion",
        "--config",
        "config",
        "--schedule",
        "schedule",
        "--release-root",
        "release",
        "--output-root",
        "output",
        "--robot-state-root",
        "state",
        "--dataset-role",
        "CONFIRM",
        "--report",
        str(output),
        "--contact-robot",
    ]
    assert p8_preflight.main(argv) == 5
    assert output.read_bytes().endswith(b"\n")
    with pytest.raises(FileExistsError):
        p8_preflight.main(argv)


def test_low_level_stage_guards_fail_closed(tmp_path: Path) -> None:
    bad = tmp_path / "bad.json"
    bad.write_text("not-json", encoding="utf-8")
    with pytest.raises(static.StaticPreflightError, match="cannot read JSON"):
        static._json_object(bad)
    bad.write_text("[]", encoding="utf-8")
    with pytest.raises(static.StaticPreflightError, match="expected JSON object"):
        static._json_object(bad)

    root = tmp_path / "root"
    root.mkdir()
    outside = tmp_path / "outside"
    outside.write_text("x", encoding="utf-8")
    with pytest.raises(static.StaticPreflightError, match="inside stage"):
        static._strict_file(root, outside)
    link = root / "link"
    link.symlink_to(outside)
    with pytest.raises(static.StaticPreflightError, match="symlink"):
        static._strict_file(root, link)

    with pytest.raises(static.StaticPreflightError, match="must be an array"):
        static._runtime_index(root, {"runtime_paths": None})
    with pytest.raises(static.StaticPreflightError, match="malformed"):
        static._runtime_index(root, {"runtime_paths": [[]]})
    with pytest.raises(static.StaticPreflightError, match="invalid or duplicate"):
        static._runtime_index(
            root,
            {
                "runtime_paths": [
                    {"relative_path": "../bad", "raw_sha256": "0" * 64, "size_bytes": 0}
                ]
            },
        )
    with pytest.raises(static.StaticPreflightError, match="must be an array"):
        static._materialization({"config_materializations": None}, "NAV", "x", "0" * 64)
    with pytest.raises(static.StaticPreflightError, match="missing unique"):
        static._materialization({"config_materializations": []}, "NAV", "x", "0" * 64)


def test_gate_b_builder_seals_exact_two_reports(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root, _, _ = _stage(tmp_path)
    state = tmp_path / "robot-state"
    state.mkdir()
    evidence = tmp_path / "gate_b"
    monkeypatch.setattr(static, "load_experiment_config", _config)
    live = static.LiveChecks(True, True, True, True, True, True, True, True, True, True)
    report, exit_code = release.build_gate_b(
        root,
        evidence,
        state.resolve(),
        live_probe=lambda *_args: live,
    )
    assert exit_code == 0
    assert report["status"] == "PASS"
    assert report["blockers"] == []
    metrics = report["gate_metrics"]
    assert metrics["schema_version"] == "p8.gate-b-metrics.v1"
    assert [item["protocol"] for item in metrics["static_preflight_reports"]] == [
        "NAV",
        "SHIFT",
    ]
    assert metrics["nonzero_command_count"] == 0
    assert {path.name for path in evidence.iterdir()} == {
        "nav_static_preflight_report.json",
        "shift_static_preflight_report.json",
        "evidence_manifest.json",
        "checksums.sha256",
    }
    manifest = json.loads((evidence / "evidence_manifest.json").read_bytes())
    assert manifest["gate_id"] == "B"
    assert {item["artifact_kind"] for item in manifest["files"]} == {"GATE_B_EVIDENCE"}
    assert report["report_preimage_sha256"] == semantic_sha256(
        report, exclude_fields=frozenset({"report_preimage_sha256"})
    )


def test_gate_b_builder_preserves_honest_failure_evidence(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    root, _, _ = _stage(tmp_path)
    state = tmp_path / "robot-state"
    state.mkdir()
    monkeypatch.setattr(static, "load_experiment_config", _config)
    monkeypatch.setattr(static, "commissioned_live_probe", static.unavailable_live_probe)
    report, exit_code = release.build_gate_b(
        root,
        tmp_path / "gate_b",
        state.resolve(),
    )
    assert exit_code == 5
    assert report["status"] == "FAIL"
    assert len(report["gate_metrics"]["static_preflight_reports"]) == 2
    assert [item["exit_code"] for item in report["commands"]] == [5, 5]
    assert "LIVE_PROBE_NOT_COMMISSIONED" in report["blockers"]
    with pytest.raises(release.ReleaseError, match="already exists"):
        release.build_gate_b(
            root,
            tmp_path / "gate_b",
            state.resolve(),
        )


def test_evidence_sealer_rejects_unknown_gate(tmp_path: Path) -> None:
    source = tmp_path / "source"
    source.mkdir()
    with pytest.raises(release.ReleaseError, match="gate ID"):
        release._seal_evidence(source, tmp_path / "evidence", COMMIT, gate_id="D")


def test_integration_stage_builder_freezes_exact_role_views(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    for role, qualifier, run_id in (
        ("DEV", "dev", "p8-dev-gate-a-source"),
        ("CONFIRM", "confirmatory", "p8-confirm-gate-a-source"),
    ):
        schedule = tmp_path / role.lower()
        assert (
            p8_generate_schedules.main(
                [
                    "generate",
                    "--nav-template",
                    str(ROOT / f"configs/experiments/p8_real_nav_{qualifier}_template.yaml"),
                    "--shift-template",
                    str(ROOT / f"configs/experiments/p8_real_shift_{qualifier}_template.yaml"),
                    "--run-id",
                    run_id,
                    "--dataset-role",
                    role,
                    "--output-dir",
                    str(schedule),
                    "--report",
                    str(tmp_path / f"{role.lower()}-schedule-report.json"),
                ]
            )
            == 0
        )

    gate_a = tmp_path / "gate_a_software.json"
    gate_a.write_text("{}\n", encoding="utf-8")
    approval_root = tmp_path / "approvals"
    (approval_root / "requests").mkdir(parents=True)
    (approval_root / "approvals").mkdir()
    evidence_root = tmp_path / "evidence"
    gate_evidence = evidence_root / "gate_a"
    gate_evidence.mkdir(parents=True)
    (gate_evidence / "proof.bin").write_bytes(b"gate-a-proof")
    digest_file = tmp_path / "container-digest.txt"
    digest_file.write_text(DIGEST + "\n", encoding="ascii")
    gate_report = {
        "gate_id": "A",
        "status": "PASS",
        "robot_id": "go2-gate-a-software-fixture",
        "run_id": "p8-confirm-gate-a-source",
        "source_commit": COMMIT,
        "remote_commit": COMMIT,
        "remote_ref": "origin/test",
        "report_preimage_sha256": "c" * 64,
    }
    monkeypatch.setattr(
        integration,
        "_verify_signed_gate_a",
        lambda *_args: (gate_report, (), gate_evidence),
    )
    environment = [
        (
            "analysis_requirements",
            "env/analysis/requirements-p8.lock.txt",
            "environment/analysis_requirements.lock.txt",
            ROOT / "env/analysis/requirements-p8.lock.txt",
        ),
        (
            "robot_container_recipe",
            "env/robot/Dockerfile",
            "environment/robot.Dockerfile",
            ROOT / "env/robot/Dockerfile",
        ),
    ]
    monkeypatch.setattr(integration, "_environment", lambda *_args: environment)
    real_run = subprocess.run

    def fake_run(argv: object, **kwargs: object) -> subprocess.CompletedProcess[Any]:
        command = list(argv)  # type: ignore[arg-type]
        if command[:3] == ["git", "rev-parse", "HEAD"]:
            return subprocess.CompletedProcess(command, 0, (COMMIT + "\n").encode(), b"")
        if command[:2] == ["git", "status"]:
            return subprocess.CompletedProcess(command, 0, b"", b"")
        return real_run(argv, **kwargs)  # type: ignore[arg-type]

    monkeypatch.setattr(integration.subprocess, "run", fake_run)
    output = tmp_path / "integration-stage"
    report_path = tmp_path / "stage-report.json"
    report, exit_code = integration.stage_integration(
        repository_root=ROOT,
        nav_template=(ROOT / "configs/experiments/p8_real_nav_confirmatory_template.yaml"),
        shift_template=(ROOT / "configs/experiments/p8_real_shift_confirmatory_template.yaml"),
        dev_schedule_dir=tmp_path / "dev",
        confirm_schedule_dir=tmp_path / "confirm",
        topic_map=ROOT / "configs/hardware/go2/topic_map.yaml",
        safety=ROOT / "configs/hardware/go2/p8_real_safety.yaml",
        extrinsic=(ROOT / "configs/hardware/go2/reference_to_base_extrinsic.yaml"),
        trust_registry=ROOT / "configs/hardware/go2/human_trust_registry.yaml",
        criteria=ROOT / "configs/experiments/p8_safety_review_criteria.yaml",
        analysis_plan_template=(ROOT / "configs/experiments/p8_analysis_plan_template.yaml"),
        container_image_digest_file=digest_file,
        gate_a=gate_a,
        gate_approval_root=approval_root,
        gate_evidence_root=evidence_root,
        output_dir=output,
        report_path=report_path,
        now=lambda: "2026-08-07T08:00:00Z",
    )
    assert exit_code == 0
    assert report["operation"] == "STAGE_INTEGRATION"
    resolved, manifest, runtime = static.load_integration_stage(output)
    assert resolved == output
    assert [
        item["dataset_role"] + "/" + item["protocol"]
        for item in manifest["config_materializations"]
    ] == [
        "DEV/NAV",
        "DEV/SHIFT",
        "CONFIRM/NAV",
        "CONFIRM/SHIFT",
    ]
    assert (
        runtime["views/DEV/schedules/schedule_manifest.json"][0]
        != runtime["views/CONFIRM/schedules/schedule_manifest.json"][0]
    )
    tools = json.loads((output / "common/tools_manifest.json").read_bytes())
    assert len(tools["entries"]) == 14
    assert all(
        (output / "common" / item["release_wrapper_path"]).stat().st_mode & 0o777 == 0o555
        for item in tools["entries"]
    )


def test_commissioned_probe_runtime_failure_is_typed(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(static, "_live_probe_executable", lambda: Path("/probe"))
    monkeypatch.setattr(
        static.subprocess,
        "run",
        lambda *_args, **_kwargs: SimpleNamespace(
            returncode=1, stdout="", stderr="ROS boundary failed"
        ),
    )
    result = static.commissioned_live_probe(
        Path("/stage"),
        Path("/config"),
        Path("/schedule"),
        Path("/state"),
    )
    assert result.reason_codes == ("LIVE_PROBE_TECHNICAL_FAILURE",)
    assert not any(getattr(result, field) for field in static.LIVE_FIELDS)


def test_commissioned_probe_strict_json_crosses_process_boundary(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    values: dict[str, object] = {field: True for field in static.LIVE_FIELDS}
    values.update(nonzero_command_count=0, reason_codes=[])
    monkeypatch.setattr(static, "_live_probe_executable", lambda: Path("/probe"))
    monkeypatch.setattr(
        static.subprocess,
        "run",
        lambda *_args, **_kwargs: SimpleNamespace(
            returncode=0,
            stdout=json.dumps(values, sort_keys=True, separators=(",", ":")),
            stderr="",
        ),
    )
    result = static.commissioned_live_probe(
        Path("/stage"),
        Path("/config"),
        Path("/schedule"),
        Path("/state"),
    )
    assert all(getattr(result, field) for field in static.LIVE_FIELDS)
    assert result.nonzero_command_count == 0
    assert result.reason_codes == ()


@pytest.mark.parametrize(
    "values",
    (
        {"topic_contract_passed": 1},
        {"nonzero_command_count": True},
        {"reason_codes": ["B", "A"]},
    ),
)
def test_live_probe_json_rejects_noncanonical_values(values: dict[str, object]) -> None:
    payload: dict[str, object] = {field: False for field in static.LIVE_FIELDS}
    payload.update(nonzero_command_count=0, reason_codes=[])
    payload.update(values)
    with pytest.raises(ValueError):
        static._parse_live_probe_output(json.dumps(payload))
