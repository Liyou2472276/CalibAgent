"""Build/finalize P8 gates and later immutable release stages."""

from __future__ import annotations

import argparse
import os
from pathlib import Path

from calibagent.hardware.go2.canonical import canonical_json
from calibagent.hardware.go2.integration_stage import stage_integration
from calibagent.hardware.go2.release import build_gate_a, build_gate_b, finalize_gate_report


def _path_arguments(parser: argparse.ArgumentParser, *names: str) -> None:
    for name in names:
        parser.add_argument(f"--{name.replace('_', '-')}", type=Path, required=True)


def _write_new(path: Path, value: dict[str, object]) -> None:
    target = path.parent.resolve(strict=True) / path.name
    descriptor = os.open(target, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
    with os.fdopen(descriptor, "wb") as stream:
        stream.write(canonical_json(value) + b"\n")
        stream.flush()
        os.fsync(stream.fileno())


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="calibagent-p8-freeze-release")
    commands = parser.add_subparsers(dest="command", required=True)
    gate_a = commands.add_parser("build-gate-a")
    _path_arguments(
        gate_a, "repository_root", "nav_template", "shift_template", "evidence_dir", "output"
    )
    gate_a.add_argument("--remote-ref", required=True)
    finalize = commands.add_parser("finalize-gate-report")
    _path_arguments(
        finalize, "unsigned_report", "approval_request", "trust_registry", "artifact_root", "output"
    )
    finalize.add_argument("--approval", type=Path, action="append", required=True)
    stage = commands.add_parser("stage-integration")
    _path_arguments(
        stage, "repository_root", "nav_template", "shift_template", "dev_schedule_dir",
        "confirm_schedule_dir", "topic_map", "safety", "extrinsic", "trust_registry",
        "criteria", "analysis_plan_template", "container_image_digest_file", "gate_a",
        "gate_approval_root", "gate_evidence_root", "output_dir", "report",
    )
    gate_b = commands.add_parser("build-gate-b")
    _path_arguments(gate_b, "integration_stage", "output_root", "robot_state_root", "output")
    gate_c = commands.add_parser("build-gate-c")
    _path_arguments(
        gate_c, "repository_root", "integration_stage", "gate_b", "gate_approval_root",
        "hil_evidence_dir", "output",
    )
    seal_dev = commands.add_parser("seal-dev")
    _path_arguments(
        seal_dev, "integration_stage", "gate_b", "gate_c", "gate_approval_root",
        "gate_evidence_root", "output_dir", "report",
    )
    prepare = commands.add_parser("prepare")
    _path_arguments(
        prepare, "repository_root", "integration_stage", "gate_b", "gate_c",
        "dev_delivery_root", "output_dir", "report",
    )
    prepare.add_argument("--remote-ref", required=True)
    gate_d = commands.add_parser("build-gate-d")
    _path_arguments(gate_d, "candidate", "dev_delivery_root", "output")
    seal = commands.add_parser("seal")
    _path_arguments(seal, "candidate", "gate_d", "gate_approval_root", "output_dir", "report")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.command == "build-gate-a":
        report, exit_code = build_gate_a(
            args.repository_root,
            args.nav_template,
            args.shift_template,
            args.remote_ref,
            args.evidence_dir,
        )
        _write_new(args.output, report)
        return exit_code
    if args.command == "stage-integration":
        report, exit_code = stage_integration(
            repository_root=args.repository_root,
            nav_template=args.nav_template,
            shift_template=args.shift_template,
            dev_schedule_dir=args.dev_schedule_dir,
            confirm_schedule_dir=args.confirm_schedule_dir,
            topic_map=args.topic_map,
            safety=args.safety,
            extrinsic=args.extrinsic,
            trust_registry=args.trust_registry,
            criteria=args.criteria,
            analysis_plan_template=args.analysis_plan_template,
            container_image_digest_file=args.container_image_digest_file,
            gate_a=args.gate_a,
            gate_approval_root=args.gate_approval_root,
            gate_evidence_root=args.gate_evidence_root,
            output_dir=args.output_dir,
            report_path=args.report,
        )
        _write_new(args.report, report)
        return exit_code
    if args.command == "build-gate-b":
        report, exit_code = build_gate_b(
            args.integration_stage,
            args.output_root,
            args.robot_state_root,
        )
        _write_new(args.output, report)
        return exit_code

    if args.command == "finalize-gate-report":
        report = finalize_gate_report(
            args.unsigned_report,
            args.approval_request,
            args.approval,
            args.trust_registry,
            args.artifact_root,
        )
        expected = {
            "A": "gate_a_software.json",
            "B": "gate_b_static_integration.json",
            "C": "gate_c_hil.json",
            "D": "gate_d_confirm_ready.json",
        }[report["gate_id"]]
        if args.output.name != expected:
            raise ValueError(f"signed report basename must equal {expected}")
        _write_new(args.output, report)
        return 0
    raise RuntimeError(f"{args.command} requires S11 hardware facts or S12 DEV evidence")


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
