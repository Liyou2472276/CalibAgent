"""P8 delivery export command surface."""

from __future__ import annotations

import argparse
from pathlib import Path


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="calibagent-p8-export")
    commands = parser.add_subparsers(dest="command", required=True)
    build = commands.add_parser("build")
    build.add_argument("--run-root", type=Path, required=True)
    build.add_argument("--frozen-release", type=Path, required=True)
    build.add_argument("--output-dir", type=Path, required=True)
    build.add_argument(
        "--dataset-role", choices=("DEV", "CONFIRM", "TEST_FIXTURE"), required=True
    )
    build.add_argument("--build-input-lock-manifest", action="store_true", required=True)
    build.add_argument("--report", type=Path, required=True)
    seal = commands.add_parser("seal-final")
    seal.add_argument("--delivery-root", type=Path, required=True)
    seal.add_argument("--frozen-release", type=Path, required=True)
    seal.add_argument("--input-lock-manifest", type=Path, required=True)
    seal.add_argument("--data-lock-commit", type=Path, required=True)
    seal.add_argument("--analysis", type=Path, required=True)
    seal.add_argument("--report", type=Path, required=True)
    return parser


def main(argv: list[str] | None = None) -> int:
    build_parser().parse_args(argv)
    raise RuntimeError("production export requires a sealed run/release")


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
