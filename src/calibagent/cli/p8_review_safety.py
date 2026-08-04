"""Blind P8 safety-review and data-lock command surface."""

from __future__ import annotations

import argparse
from pathlib import Path


def _path(parser: argparse.ArgumentParser, *names: str) -> None:
    for name in names:
        parser.add_argument(f"--{name.replace('_', '-')}", type=Path, required=True)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="calibagent-p8-review-safety")
    commands = parser.add_subparsers(dest="command", required=True)
    bundle = commands.add_parser("prepare-bundle")
    _path(bundle, "run_root", "config", "video", "sensor_evidence", "output_dir")
    bundle.add_argument("--safety-event-id", required=True)
    bundle.add_argument("--contact-evidence", type=Path)
    bundle.add_argument("--geometry-evidence", type=Path)
    bundle.add_argument("--age-recipient", required=True)
    decision = commands.add_parser("prepare-decision")
    _path(decision, "bundle", "output")
    decision.add_argument("--verdict", choices=("serious", "not_serious"), required=True)
    decision.add_argument("--reason-code", action="append", required=True)
    request = commands.add_parser("prepare-review-request")
    _path(request, "run_root", "bundle", "decision", "custodian_link", "trust_registry", "output")
    request.add_argument("--age-identity-fd", type=int, required=True)
    commit = commands.add_parser("commit-review")
    _path(
        commit, "bundle", "decision", "approval_request", "reviewer_approval",
        "safety_reviewer_approval", "output",
    )
    ingest = commands.add_parser("ingest-review")
    _path(
        ingest, "run_root", "bundle", "decision", "approval_request", "reviewer_approval",
        "safety_reviewer_approval", "blind_receipt", "custodian_link", "output_root",
    )
    ingest.add_argument("--age-identity-fd", type=int, required=True)
    ingest.add_argument("--commit", action="store_true")
    lock_request = commands.add_parser("prepare-lock-request")
    _path(lock_request, "delivery_root", "input_lock_manifest", "output_root")
    lock = commands.add_parser("lock")
    _path(
        lock, "delivery_root", "input_lock_manifest", "approval_request", "pi_approval",
        "data_custodian_approval", "output_root",
    )
    lock.add_argument("--commit", action="store_true")
    return parser


def main(argv: list[str] | None = None) -> int:
    build_parser().parse_args(argv)
    raise RuntimeError("safety review requires sealed run evidence")


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
