"""P8 static no-motion preflight entry point."""

from __future__ import annotations

import argparse
import os
from pathlib import Path

from calibagent.hardware.go2.canonical import canonical_json
from calibagent.hardware.go2.static_preflight import run_static_preflight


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


def _write_new(path: Path, value: dict[str, object]) -> None:
    target = path.parent.resolve(strict=True) / path.name
    descriptor = os.open(target, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
    try:
        with os.fdopen(descriptor, "wb") as stream:
            stream.write(canonical_json(value) + b"\n")
            stream.flush()
            os.fsync(stream.fileno())
    except BaseException:
        target.unlink(missing_ok=True)
        raise


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    report, exit_code = run_static_preflight(
        config_path=args.config,
        schedule_path=args.schedule,
        release_root=args.release_root,
        output_root=args.output_root,
        robot_state_root=args.robot_state_root,
        dataset_role=args.dataset_role,
        contact_robot=args.contact_robot,
    )
    _write_new(args.report, report)
    return exit_code


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
