"""Read-only P8 delivery validator command surface."""

from __future__ import annotations

import argparse
from pathlib import Path


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="calibagent-p8-validate-delivery")
    parser.add_argument("--delivery-root", type=Path, required=True)
    parser.add_argument("--frozen-release", type=Path, required=True)
    parser.add_argument("--phase", choices=("pre-lock", "final"), required=True)
    parser.add_argument("--report", type=Path, required=True)
    parser.add_argument("--fixture-profile", choices=("mini",))
    return parser


def main(argv: list[str] | None = None) -> int:
    build_parser().parse_args(argv)
    raise RuntimeError("CLI delivery validation requires a frozen release manifest")


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
