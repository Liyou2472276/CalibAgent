"""P8 confirmatory analysis command surface."""

from __future__ import annotations

import argparse
from pathlib import Path


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="calibagent-p8-analyze")
    parser.add_argument("--delivery-root", type=Path, required=True)
    parser.add_argument("--input-lock-manifest", type=Path, required=True)
    parser.add_argument("--data-lock-commit", type=Path, required=True)
    parser.add_argument("--analysis-plan", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--verification-only", action="store_true")
    parser.add_argument("--expected", type=Path)
    return parser


def main(argv: list[str] | None = None) -> int:
    build_parser().parse_args(argv)
    raise RuntimeError("CLI analysis requires a validated locked delivery")


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
