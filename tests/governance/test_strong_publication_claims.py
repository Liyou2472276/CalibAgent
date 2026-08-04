from __future__ import annotations

import json
from pathlib import Path

import yaml

from calibagent.eval.strong_readiness import (
    audit_strong_readiness,
    build_p6_trace_receipt,
    build_p7_trace_receipt,
)

WORKSPACE = Path(__file__).resolve().parents[2]


def test_strong_p6_p7_verdict_is_go() -> None:
    report = audit_strong_readiness(WORKSPACE)
    assert report.verdict == "GO"
    assert len(report.checks) == 12
    assert all(check.passed for check in report.checks)


def test_failed_p7_confirmation_is_retained() -> None:
    summary = json.loads(
        (
            WORKSPACE / "evidence/p7_strong_confirmatory_failed/summary.json"
        ).read_text(encoding="utf-8")
    )
    report = audit_strong_readiness(WORKSPACE)
    retained = next(
        check
        for check in report.checks
        if check.check_id == "p7_failed_confirmation_retained"
    )
    assert summary["verdict"] == "NO_GO"
    assert retained.passed


def test_strong_snapshot_matches_live_audit() -> None:
    live = json.loads(audit_strong_readiness(WORKSPACE).to_json())
    frozen = json.loads(
        (
            WORKSPACE / "reports/p6_p7_strong_readiness_latest.json"
        ).read_text(encoding="utf-8")
    )
    assert frozen == live


def test_readme_keeps_simulator_claim_boundary() -> None:
    readme = (WORKSPACE / "README.md").read_text(encoding="utf-8").lower()
    assert "strong p6/p7 simulator readiness: go" in readme
    assert "first strong p7 confirmation failed" in readme
    assert "real-robot online active calibration remains p8" in readme


def test_full_resolution_trace_receipts_reproduce_or_remain_manifest_bound() -> None:
    criteria = yaml.safe_load(
        (
            WORKSPACE / "configs/audit/icra_p6_p7_strong.yaml"
        ).read_text(encoding="utf-8")
    )
    raw_manifests = [
        WORKSPACE / str(criteria["p6_raw"]["manifest"]),
        WORKSPACE / str(criteria["p7_raw"]["manifest"]),
    ]
    if not all(path.is_file() for path in raw_manifests):
        for phase, section_name, evidence_name in (
            ("P6", "p6", "p6_strong_confirmatory"),
            ("P7", "p7", "p7_strong_confirmatory_v2"),
        ):
            evidence = WORKSPACE / "evidence" / evidence_name
            receipt = json.loads((evidence / "trace_audit.json").read_text(encoding="utf-8"))
            source = json.loads((evidence / "source_manifest.json").read_text(encoding="utf-8"))
            packaged = json.loads((evidence / "manifest.json").read_text(encoding="utf-8"))
            expected_count = 12 if phase == "P6" else 42
            assert receipt["phase"] == phase
            assert receipt["all_passed"] is True
            assert receipt["trace_count"] == expected_count == len(receipt["traces"])
            assert receipt["source_manifest_sha256"] == packaged["source_output_manifest_sha256"]
            assert all(
                item["passed"] is True
                and item["sha256"] == source["artifacts"][path]["sha256"]
                for path, item in receipt["traces"].items()
            )
            assert criteria[section_name]["trace_receipt"].endswith("trace_audit.json")
        return

    p6 = build_p6_trace_receipt(WORKSPACE, dict(criteria["p6_raw"]))
    p7 = build_p7_trace_receipt(WORKSPACE, dict(criteria["p7_raw"]))
    expected_p6 = json.loads(
        (
            WORKSPACE / "evidence/p6_strong_confirmatory/trace_audit.json"
        ).read_text(encoding="utf-8")
    )
    expected_p7 = json.loads(
        (
            WORKSPACE / "evidence/p7_strong_confirmatory_v2/trace_audit.json"
        ).read_text(encoding="utf-8")
    )
    assert p6 == expected_p6
    assert p7 == expected_p7
