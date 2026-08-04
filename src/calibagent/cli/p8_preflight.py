"""P8 static no-motion preflight entry point."""

from __future__ import annotations

import argparse
from pathlib import Path


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="calibagent-p8-preflight")
    subparsers = parser.add_subparsers(dest="command", required=True)
    static = subparsers.add_parser("static-no-motion")
    static.add_argument("--config", type=Path, required=True)
    static.add_argument("--schedule", type=Path, required=True)
    static.add_argument("--release-root", type=Path, required=True)
    static.add_argument("--output-root", type=Path, required=True)
    static.add_argument("--robot-state-root", type=Path, required=True)
    static.add_argument("--dataset-role", choices=("DEV", "CONFIRM"), required=True)
    static.add_argument("--report", type=Path, required=True)
    static.add_argument("--contact-robot", action="store_true")
    return parser


def main(argv: list[str] | None = None) -> int:
    build_parser().parse_args(argv)
    raise RuntimeError("static preflight requires an S11 commissioned integration stage")


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
