"""Read-only P8 journal replay command surface."""

from __future__ import annotations

import argparse
from pathlib import Path


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="calibagent-p8-replay")
    parser.add_argument("--run-root", type=Path, required=True)
    parser.add_argument("--release-root", type=Path, required=True)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--through-checkpoint", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--verify-only", action="store_true", required=True)
    return parser


def main(argv: list[str] | None = None) -> int:
    build_parser().parse_args(argv)
    raise RuntimeError("repository replay CLI requires a sealed run-root manifest")


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
