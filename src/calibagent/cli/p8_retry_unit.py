"""Fail-closed P8 technical retry command surface."""

from __future__ import annotations

import argparse
from pathlib import Path


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="calibagent-p8-retry-unit")
    parser.add_argument("--run-root", type=Path, required=True)
    parser.add_argument("--release-root", type=Path, required=True)
    parser.add_argument("--robot-state-root", type=Path, required=True)
    parser.add_argument("--approval-inbox", type=Path, required=True)
    parser.add_argument("--scientific-unit-id", required=True)
    parser.add_argument("--retry-request-uuid", required=True)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--arm", action="store_true")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.arm:
        raise RuntimeError("retry arming requires a signed release and eligible technical abort")
    raise RuntimeError("retry eligibility requires a sealed run")


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
