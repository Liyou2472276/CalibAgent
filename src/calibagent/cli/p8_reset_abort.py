"""P8 abort-latch acknowledgement/reset command surface."""

from __future__ import annotations

import argparse
from pathlib import Path


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="calibagent-p8-reset-abort")
    commands = parser.add_subparsers(dest="command", required=True)
    prepare = commands.add_parser("prepare")
    prepare.add_argument("--mode", choices=("technical-ack", "safety-reset"), required=True)
    prepare.add_argument("--run-id", required=True)
    prepare.add_argument("--robot-id", required=True)
    prepare.add_argument("--dataset-role", choices=("DEV", "CONFIRM"), required=True)
    prepare.add_argument("--config", type=Path, required=True)
    prepare.add_argument("--output-root", type=Path, required=True)
    prepare.add_argument("--robot-state-root", type=Path, required=True)
    prepare.add_argument("--reason", required=True)
    prepare.add_argument("--expected-latch-reason", required=True)
    prepare.add_argument("--trust-registry", type=Path, required=True)
    prepare.add_argument("--reset-request-output", type=Path, required=True)
    prepare.add_argument("--approval-request-output", type=Path, required=True)
    prepare.add_argument("--report", type=Path, required=True)
    apply = commands.add_parser("apply")
    apply.add_argument("--reset-request", type=Path, required=True)
    apply.add_argument("--approval-request", type=Path, required=True)
    apply.add_argument("--config", type=Path, required=True)
    apply.add_argument("--output-root", type=Path, required=True)
    apply.add_argument("--robot-state-root", type=Path, required=True)
    apply.add_argument("--operator-approval", type=Path, required=True)
    apply.add_argument("--safety-operator-approval", type=Path, required=True)
    apply.add_argument("--report", type=Path, required=True)
    return parser


def main(argv: list[str] | None = None) -> int:
    build_parser().parse_args(argv)
    raise RuntimeError("reset requires a commissioned watchdog and signed approvals")


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
