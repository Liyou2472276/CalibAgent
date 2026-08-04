"""Fail-closed P8 SHIFT runner command surface."""

from __future__ import annotations

import argparse
from pathlib import Path

SHIFT_IDS = (
    "R1_command_gain_coupling",
    "R2_payload_com",
    "R3_surface_friction",
    "R4_mixed_context",
)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="calibagent-p8-run-shift")
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--schedule", type=Path, required=True)
    parser.add_argument("--release-root", type=Path, required=True)
    parser.add_argument("--output-root", type=Path, required=True)
    parser.add_argument("--robot-state-root", type=Path, required=True)
    parser.add_argument("--approval-inbox", type=Path, required=True)
    parser.add_argument("--dataset-role", choices=("DEV", "CONFIRM"), required=True)
    parser.add_argument("--shift-id", choices=SHIFT_IDS, required=True)
    parser.add_argument("--block-id", required=True)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--resume-run-id")
    parser.add_argument("--arm", action="store_true")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.arm:
        raise RuntimeError("arming is unavailable before signed Gates A-D and S11 commissioning")
    raise RuntimeError("SHIFT planning requires a sealed DEV or CONFIRM release")


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
