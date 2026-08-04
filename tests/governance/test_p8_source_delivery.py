"""Governance checks for the source-only P8 delivery boundary."""

from __future__ import annotations

import json
from pathlib import Path

from calibagent.cli.audit_p8_source import (
    CONFIG_SOURCES,
    EXPORTED_SCHEMAS,
    P8_SOURCE_PATHS,
    SCHEMAS,
)

ROOT = Path(__file__).resolve().parents[2]


def test_every_normative_p8_source_path_exists_as_regular_file() -> None:
    for relative in (*P8_SOURCE_PATHS, *CONFIG_SOURCES):
        path = ROOT / relative
        assert path.is_file(), relative
        assert not path.is_symlink(), relative


def test_every_normative_p8_schema_is_closed() -> None:
    paths = [ROOT / "schemas/p8" / f"{name}.schema.json" for name in SCHEMAS]
    paths += [
        ROOT / "schemas/p8/exported_tables" / f"{name}.schema.json"
        for name in EXPORTED_SCHEMAS
    ]
    assert len(paths) == len(set(paths))
    for path in paths:
        schema = json.loads(path.read_bytes())
        assert schema["$schema"] == "https://json-schema.org/draft/2020-12/schema"
        if path.name != "common.schema.json":
            assert schema["additionalProperties"] is False


def test_gate_a_generated_artifacts_are_ignored_not_source_inputs() -> None:
    ignore = (ROOT / ".gitignore").read_text(encoding="utf-8")
    for relative in (
        "/reports/p8_gate_evidence/",
        "/reports/p8_gate_approvals/",
        "/reports/p8_gates/",
    ):
        assert relative in ignore
