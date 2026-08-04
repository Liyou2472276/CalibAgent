"""Only repository entry point for P8 human approval requests and signatures."""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
from typing import Any

from calibagent.hardware.go2.canonical import canonical_json
from calibagent.hardware.go2.operator_gate import (
    load_registry,
    prepare_gate_request,
    sign_request,
    verify_request,
)


def _object(path: Path) -> dict[str, Any]:
    resolved = path.resolve(strict=True)
    value = json.loads(resolved.read_bytes())
    if not isinstance(value, dict):
        raise ValueError(f"expected JSON object: {path}")
    return value


def _write_new(path: Path, value: dict[str, Any]) -> None:
    parent = path.parent.resolve(strict=True)
    target = parent / path.name
    descriptor = os.open(target, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(descriptor, "wb") as stream:
        stream.write(canonical_json(value) + b"\n")
        stream.flush()
        os.fsync(stream.fileno())


def _read_secret(descriptor: int) -> bytes:
    chunks: list[bytes] = []
    try:
        while True:
            chunk = os.read(descriptor, 4096)
            if not chunk:
                break
            chunks.append(chunk)
    finally:
        os.close(descriptor)
    secret = b"".join(chunks)
    if not secret:
        raise ValueError("private key descriptor was empty")
    return secret


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="calibagent-p8-sign-approval")
    commands = parser.add_subparsers(dest="command", required=True)
    prepare = commands.add_parser("prepare-request")
    prepare.add_argument(
        "--purpose", choices=("SCOPE", "CHANGEOVER", "CONTEXT_RETURN", "RESET", "GATE_REPORT"), required=True
    )
    prepare.add_argument("--subject", type=Path, required=True)
    prepare.add_argument("--trust-registry", type=Path, required=True)
    prepare.add_argument("--output", type=Path, required=True)
    preview = commands.add_parser("preview")
    preview.add_argument("--request", type=Path, required=True)
    preview.add_argument("--trust-registry", type=Path, required=True)
    preview.add_argument("--person-id", required=True)
    preview.add_argument("--role", required=True)
    sign = commands.add_parser("sign")
    sign.add_argument("--request", type=Path, required=True)
    sign.add_argument("--trust-registry", type=Path, required=True)
    sign.add_argument("--person-id", required=True)
    sign.add_argument("--role", required=True)
    sign.add_argument("--ed25519-private-key-fd", type=int, required=True)
    sign.add_argument("--output", type=Path, required=True)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.command == "prepare-request":
        if args.purpose != "GATE_REPORT":
            raise ValueError("this source-only build can prepare only GATE_REPORT requests")
        _write_new(args.output, prepare_gate_request(_object(args.subject), args.trust_registry))
        return 0
    request = _object(args.request)
    verify_request(request, args.trust_registry)
    registry = load_registry(args.trust_registry)
    matching = [person for person in registry["people"] if person["person_id"] == args.person_id]
    if len(matching) != 1 or args.role not in matching[0]["roles"]:
        raise ValueError("person/role is not trusted")
    if args.command == "preview":
        print(
            canonical_json(
                {
                    "request_sha256": request["request_sha256"],
                    "person_id": args.person_id,
                    "key_id": matching[0]["key_id"],
                    "role": args.role,
                }
            ).decode("utf-8")
        )
        return 0
    secret = _read_secret(args.ed25519_private_key_fd)
    try:
        approval = sign_request(
            request,
            args.trust_registry,
            person_id=args.person_id,
            role=args.role,
            private_key_bytes=secret,
        )
    finally:
        secret = b"\0" * len(secret)
    _write_new(args.output, approval)
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
