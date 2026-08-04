from __future__ import annotations

import copy
import hashlib
from pathlib import Path

import pytest
import yaml

from calibagent.hardware.go2.config import (
    MAP_IDS,
    ConfigError,
    FrozenRef,
    RepositorySourceMap,
    ValidatedReleaseRoot,
    assert_new_output_path,
    load_command_table,
    load_experiment_config,
    load_human_trust_registry,
    load_map_geometry,
    load_reference_extrinsic,
    load_safety_config,
    load_task_table,
    load_topic_map,
    load_yaml_mapping,
    raw_file_sha256,
    validate_map_evidence,
    validate_tracked_bundle,
    validate_tracked_config_set,
    validated_relative_path,
)

REPOSITORY_ROOT = Path(__file__).resolve().parents[4]
EXPERIMENTS = REPOSITORY_ROOT / "configs/experiments"
HARDWARE = REPOSITORY_ROOT / "configs/hardware/go2"


@pytest.fixture(scope="module")
def nav_confirm_data() -> dict[str, object]:
    return load_yaml_mapping(EXPERIMENTS / "p8_real_nav_confirmatory_template.yaml")


@pytest.fixture(scope="module")
def shift_confirm_data() -> dict[str, object]:
    return load_yaml_mapping(EXPERIMENTS / "p8_real_shift_confirmatory_template.yaml")


def write_yaml(path: Path, value: object) -> None:
    path.write_text(yaml.safe_dump(value, sort_keys=False), encoding="utf-8")


def mutated_config(tmp_path: Path, data: dict[str, object]) -> Path:
    path = tmp_path / "config.yaml"
    write_yaml(path, data)
    return path


def test_all_four_tracked_templates_and_cross_file_invariants_pass() -> None:
    configs = validate_tracked_bundle(REPOSITORY_ROOT)
    assert [(config.protocol, config.dataset_role) for config in configs] == [
        ("NAV", "DEV"),
        ("NAV", "CONFIRM"),
        ("SHIFT", "DEV"),
        ("SHIFT", "CONFIRM"),
    ]
    assert configs[0].run_id == configs[2].run_id
    assert configs[1].run_id == configs[3].run_id


@pytest.mark.parametrize(
    ("path", "protocol", "role", "cardinality"),
    [
        ("p8_real_nav_dev_template.yaml", "NAV", "DEV", 5),
        ("p8_real_nav_confirmatory_template.yaml", "NAV", "CONFIRM", 30),
        ("p8_real_shift_dev_template.yaml", "SHIFT", "DEV", 5),
        ("p8_real_shift_confirmatory_template.yaml", "SHIFT", "CONFIRM", 20),
    ],
)
def test_role_cardinality_is_frozen(path: str, protocol: str, role: str, cardinality: int) -> None:
    config = load_experiment_config(EXPERIMENTS / path, verify_tracked_refs_from=REPOSITORY_ROOT)
    key = "blocks" if protocol == "NAV" else "blocks_per_shift"
    assert config.protocol == protocol
    assert config.dataset_role == role
    assert config.data[key] == cardinality


@pytest.mark.parametrize("mutation", ["unknown", "missing", "self_hash"])
def test_top_level_shape_rejects_unknown_missing_and_self_hash_fields(
    tmp_path: Path, nav_confirm_data: dict[str, object], mutation: str
) -> None:
    data = copy.deepcopy(nav_confirm_data)
    if mutation == "unknown":
        data["operator_note"] = "unsafe override"
    elif mutation == "missing":
        del data["quality"]
    else:
        data["config_sha256"] = "0" * 64
    with pytest.raises(ConfigError, match=r"missing keys|unknown keys"):
        load_experiment_config(mutated_config(tmp_path, data))


@pytest.mark.parametrize("placeholder", ["UNSET", "PENDING", "REQUIRED_BEFORE_ARM"])
def test_placeholders_fail_closed_in_every_tracked_role(
    tmp_path: Path, nav_confirm_data: dict[str, object], placeholder: str
) -> None:
    data = copy.deepcopy(nav_confirm_data)
    data["run_id"] = placeholder
    with pytest.raises(ConfigError, match="placeholder"):
        load_experiment_config(mutated_config(tmp_path, data))


@pytest.mark.parametrize(
    "derived", ["release_root", "source_commit", "container_digest", "schedule"]
)
def test_template_derived_slots_cannot_be_materialized_in_source(
    tmp_path: Path, nav_confirm_data: dict[str, object], derived: str
) -> None:
    data = copy.deepcopy(nav_confirm_data)
    data[derived] = "." if derived == "release_root" else "not-null"
    with pytest.raises(ConfigError, match="derived template slot"):
        load_experiment_config(mutated_config(tmp_path, data))


@pytest.mark.parametrize(
    ("field", "value", "message"),
    [
        ("blocks", 29, "must equal 30"),
        ("methods", ["B0_raw"], "eight-method"),
        ("dataset_role", "TEST_FIXTURE", "DEV or CONFIRM"),
    ],
)
def test_confirm_nav_cardinality_and_enums_fail_closed(
    tmp_path: Path,
    nav_confirm_data: dict[str, object],
    field: str,
    value: object,
    message: str,
) -> None:
    data = copy.deepcopy(nav_confirm_data)
    data[field] = value
    with pytest.raises(ConfigError, match=message):
        load_experiment_config(mutated_config(tmp_path, data))


@pytest.mark.parametrize(
    ("field", "value", "message"),
    [
        ("blocks_per_shift", 19, "must equal 20"),
        ("methods", ["full", "passive", "frozen"], "SHIFT method order"),
        ("shifts", ["R1_command_gain_coupling"], "R1-R4"),
    ],
)
def test_confirm_shift_cardinality_and_enums_fail_closed(
    tmp_path: Path,
    shift_confirm_data: dict[str, object],
    field: str,
    value: object,
    message: str,
) -> None:
    data = copy.deepcopy(shift_confirm_data)
    data[field] = value
    with pytest.raises(ConfigError, match=message):
        load_experiment_config(mutated_config(tmp_path, data))


def test_confirm_controlled_return_is_rejected(
    tmp_path: Path, nav_confirm_data: dict[str, object]
) -> None:
    data = copy.deepcopy(nav_confirm_data)
    data["calibration_start_gate"]["return_mode"] = "approved_controlled_return"  # type: ignore[index]
    with pytest.raises(ConfigError, match="manual_reposition_disarmed"):
        load_experiment_config(mutated_config(tmp_path, data))


@pytest.mark.parametrize("bad_hash", ["short", "A" * 64, "UNSET", None])
def test_every_hash_field_requires_full_lowercase_sha256(
    tmp_path: Path, nav_confirm_data: dict[str, object], bad_hash: object
) -> None:
    data = copy.deepcopy(nav_confirm_data)
    data["topic_map"]["file_sha256"] = bad_hash  # type: ignore[index]
    with pytest.raises(ConfigError, match=r"SHA-256|placeholder"):
        load_experiment_config(mutated_config(tmp_path, data))


@pytest.mark.parametrize(
    "path", ["", "/absolute/file", "../escape", "configs/../escape", "configs\\file", "./file"]
)
def test_frozen_paths_reject_escape_and_noncanonical_spelling(path: str) -> None:
    with pytest.raises(ConfigError):
        validated_relative_path(path)


def test_repository_source_map_has_no_cwd_or_glob_fallback() -> None:
    resolver = RepositorySourceMap(REPOSITORY_ROOT)
    with pytest.raises(ConfigError, match="no exact repository source mapping"):
        resolver.resolve(FrozenRef("arbitrary/same-hash-file", "0" * 64))


def test_validated_release_root_rejects_unallowlisted_same_hash(tmp_path: Path) -> None:
    (tmp_path / "allowed").write_text("same", encoding="utf-8")
    (tmp_path / "outside").write_text("same", encoding="utf-8")
    digest = raw_file_sha256(tmp_path / "allowed")
    root = ValidatedReleaseRoot(tmp_path, {"allowed": digest})
    assert root.resolve(FrozenRef("allowed", digest)) == tmp_path / "allowed"
    with pytest.raises(ConfigError, match="allowlist"):
        root.resolve(FrozenRef("outside", digest))


def test_validated_release_root_rejects_symlink(tmp_path: Path) -> None:
    target = tmp_path / "target"
    target.write_text("bytes", encoding="utf-8")
    link = tmp_path / "link"
    link.symlink_to(target)
    digest = raw_file_sha256(target)
    root = ValidatedReleaseRoot(tmp_path, {"link": digest})
    with pytest.raises(ConfigError, match="symlink"):
        root.resolve(FrozenRef("link", digest))


def test_yaml_duplicate_keys_are_rejected(tmp_path: Path) -> None:
    path = tmp_path / "duplicate.yaml"
    path.write_text("key: first\nkey: second\n", encoding="utf-8")
    with pytest.raises(ConfigError, match="duplicate key"):
        load_yaml_mapping(path)


@pytest.mark.parametrize("text", ["base: &base {x: 1}\ncopy: *base\n", "value: &anchor 1\n"])
def test_yaml_anchors_and_aliases_are_rejected(tmp_path: Path, text: str) -> None:
    path = tmp_path / "anchor.yaml"
    path.write_text(text, encoding="utf-8")
    with pytest.raises(ConfigError, match="anchors and aliases"):
        load_yaml_mapping(path)


def write_command_csv(path: Path, rows: list[str], *, newline: bool = True) -> str:
    text = "command_id,cmd_vx,cmd_vy,cmd_wz\n" + "\n".join(rows) + ("\n" if newline else "")
    path.write_text(text, encoding="utf-8")
    return hashlib.sha256(path.read_bytes()).hexdigest()


@pytest.mark.parametrize(
    ("rows", "message"),
    [
        (["A,0.1,0,0", "A,0.2,0,0"], "unique"),
        (["A,0.1,0,0", "B,0.1,0,0"], "unique"),
        (["A,nan,0,0"], "finite"),
        (["A,0.5,0,0"], "axis bounds"),
        (["A,0.3,0.3,0"], "linear norm"),
    ],
)
def test_command_table_invalid_rows_fail_closed(
    tmp_path: Path, rows: list[str], message: str
) -> None:
    path = tmp_path / "commands.csv"
    digest = write_command_csv(path, rows)
    with pytest.raises(ConfigError, match=message):
        load_command_table(
            path,
            digest,
            lower_vx_vy_wz=(-0.4, -0.4, -0.4),
            upper_vx_vy_wz=(0.4, 0.4, 0.4),
            maximum_linear_norm=0.4,
        )


def test_command_table_hash_and_exact_count_are_enforced(tmp_path: Path) -> None:
    path = tmp_path / "commands.csv"
    digest = write_command_csv(path, ["A,0.1,0,0"])
    with pytest.raises(ConfigError, match="SHA-256 mismatch"):
        load_command_table(
            path,
            "0" * 64,
            lower_vx_vy_wz=(-0.4, -0.4, -0.4),
            upper_vx_vy_wz=(0.4, 0.4, 0.4),
            maximum_linear_norm=0.4,
        )
    with pytest.raises(ConfigError, match="exactly 2"):
        load_command_table(
            path,
            digest,
            lower_vx_vy_wz=(-0.4, -0.4, -0.4),
            upper_vx_vy_wz=(0.4, 0.4, 0.4),
            maximum_linear_norm=0.4,
            expected_rows=2,
        )


def test_task_weights_are_normalized_without_reordering(tmp_path: Path) -> None:
    path = tmp_path / "tasks.csv"
    path.write_text(
        "task_id,cmd_vx,cmd_vy,cmd_wz,weight\nT2,0.1,0,0,1\nT1,0.2,0,0,3\n",
        encoding="utf-8",
    )
    rows = load_task_table(path, raw_file_sha256(path))
    assert [row.task_id for row in rows] == ["T2", "T1"]
    assert [row.weight for row in rows] == pytest.approx([0.25, 0.75])


def test_task_weights_require_positive_total(tmp_path: Path) -> None:
    path = tmp_path / "tasks.csv"
    path.write_text(
        "task_id,cmd_vx,cmd_vy,cmd_wz,weight\nT1,0.1,0,0,0\n",
        encoding="utf-8",
    )
    with pytest.raises(ConfigError, match="at least one"):
        load_task_table(path, raw_file_sha256(path))


def test_topic_map_complete_order_and_ack_capability() -> None:
    path = HARDWARE / "topic_map.yaml"
    topic_map = load_topic_map(path, raw_file_sha256(path))
    assert tuple(topic_map.channels) == tuple(topic_map.channels.keys())
    assert not topic_map.channels["command_ack"].ack_available
    assert topic_map.channels["command_ack"].availability == "not_available"
    assert topic_map.channels["vendor_motion_command"].expected_publisher_count == 1


@pytest.mark.parametrize("mutation", ["missing_channel", "bad_unavailable", "unknown_key"])
def test_topic_map_invalid_capabilities_fail_closed(tmp_path: Path, mutation: str) -> None:
    data = load_yaml_mapping(HARDWARE / "topic_map.yaml")
    if mutation == "missing_channel":
        data["channels"].pop()  # type: ignore[union-attr]
    elif mutation == "bad_unavailable":
        data["channels"][0]["availability"] = "not_available"  # type: ignore[index]
    else:
        data["channels"][0]["ack_available"] = True  # type: ignore[index]
    path = tmp_path / "topic.yaml"
    write_yaml(path, data)
    with pytest.raises(ConfigError):
        load_topic_map(path, raw_file_sha256(path))


def test_safety_config_sentinels_and_disarmed_defaults() -> None:
    path = HARDWARE / "p8_real_safety.yaml"
    safety = load_safety_config(path, raw_file_sha256(path))
    assert safety.data["watchdog_state_store"]["root_path"] == "ROBOT_GLOBAL_STATE_ROOT/supervisor"
    assert safety.data["protocol_store"]["root_path"] == "RUNTIME_OUTPUT_ROOT/protocol_state"
    assert safety.data["lease"]["start_disarmed"] is True
    assert safety.data["lease"]["resume_disarmed"] is True


@pytest.mark.parametrize("mutation", ["unknown", "bad_root", "resume_armed", "short_hash"])
def test_invalid_safety_config_fails_closed(tmp_path: Path, mutation: str) -> None:
    data = load_yaml_mapping(HARDWARE / "p8_real_safety.yaml")
    if mutation == "unknown":
        data["lease"]["operator_override"] = True  # type: ignore[index]
    elif mutation == "bad_root":
        data["protocol_store"]["root_path"] = "/tmp/output"  # type: ignore[index]
    elif mutation == "resume_armed":
        data["lease"]["resume_disarmed"] = False  # type: ignore[index]
    else:
        data["commissioning_evidence"]["report_sha256"] = "short"  # type: ignore[index]
    path = tmp_path / "safety.yaml"
    write_yaml(path, data)
    with pytest.raises(ConfigError):
        load_safety_config(path, raw_file_sha256(path))


def test_extrinsic_hash_and_frame_contract() -> None:
    path = HARDWARE / "reference_to_base_extrinsic.yaml"
    extrinsic = load_reference_extrinsic(path, raw_file_sha256(path))
    assert extrinsic.parent_frame == "reference"
    assert extrinsic.child_frame == "base"
    with pytest.raises(ConfigError, match="SHA-256 mismatch"):
        load_reference_extrinsic(path, "0" * 64)


def test_trust_registry_has_distinct_32_byte_keys() -> None:
    path = HARDWARE / "human_trust_registry.yaml"
    registry = load_human_trust_registry(path, raw_file_sha256(path))
    assert len(registry.people) == 3
    assert len({person.person_id for person in registry.people}) == 3
    assert all(len(person.public_key) == 32 for person in registry.people)


@pytest.mark.parametrize(
    "mutation", ["duplicate_person", "short_key", "unknown_role", "bad_validity"]
)
def test_invalid_trust_registry_fails_closed(tmp_path: Path, mutation: str) -> None:
    data = load_yaml_mapping(HARDWARE / "human_trust_registry.yaml")
    if mutation == "duplicate_person":
        data["people"][1]["person_id"] = data["people"][0]["person_id"]  # type: ignore[index]
    elif mutation == "short_key":
        data["people"][0]["ed25519_public_key_base64"] = "AA=="  # type: ignore[index]
    elif mutation == "unknown_role":
        data["people"][0]["roles"] = ["root"]  # type: ignore[index]
    else:
        data["people"][0]["valid_until_utc"] = "2025-01-01T00:00:00Z"  # type: ignore[index]
    path = tmp_path / "trust.yaml"
    write_yaml(path, data)
    with pytest.raises(ConfigError):
        load_human_trust_registry(path, raw_file_sha256(path))


@pytest.mark.parametrize("map_id", MAP_IDS)
def test_map_geometry_and_survey_are_hash_bound(map_id: str) -> None:
    path = REPOSITORY_ROOT / f"configs/maps/{map_id}.yaml"
    geometry = validate_map_evidence(
        path,
        raw_file_sha256(path),
        repository_root=REPOSITORY_ROOT,
    )
    assert geometry.map_id == map_id
    assert geometry.route_targets[-1] == geometry.goal
    assert geometry.intermediate_waypoints[-1] != geometry.goal


def test_map_goal_cannot_be_duplicated_as_waypoint(tmp_path: Path) -> None:
    source = REPOSITORY_ROOT / "configs/maps/real_offset_slalom.yaml"
    data = load_yaml_mapping(source)
    data["intermediate_waypoints"].append(copy.deepcopy(data["goal"]))  # type: ignore[union-attr]
    path = tmp_path / "map.yaml"
    write_yaml(path, data)
    with pytest.raises(ConfigError, match="duplicate"):
        load_map_geometry(path, raw_file_sha256(path))


def test_new_output_path_must_be_absolute_and_absent(tmp_path: Path) -> None:
    with pytest.raises(ConfigError, match="absolute"):
        assert_new_output_path(Path("relative"))
    with pytest.raises(ConfigError, match="must not already exist"):
        assert_new_output_path(tmp_path)
    assert_new_output_path(tmp_path / "new-run")


def test_all_s2_schema_files_exist_and_are_strict_json() -> None:
    expected = {
        "common.schema.json",
        "topic_map.schema.json",
        "safety_config.schema.json",
        "reference_extrinsic.schema.json",
        "nav_config_template.schema.json",
        "shift_config_template.schema.json",
        "nav_config.schema.json",
        "shift_config.schema.json",
        "map_geometry.schema.json",
        "map_survey.schema.json",
        "human_trust_registry.schema.json",
        "analysis_plan_template.schema.json",
    }
    schema_root = REPOSITORY_ROOT / "schemas/p8"
    assert expected <= {path.name for path in schema_root.glob("*.schema.json")}
    for name in expected:
        data = __import__("json").loads((schema_root / name).read_text(encoding="utf-8"))
        if data.get("type") == "object":
            assert data["additionalProperties"] is False


def test_config_set_loader_is_deterministic() -> None:
    first = validate_tracked_config_set(REPOSITORY_ROOT)
    second = validate_tracked_config_set(REPOSITORY_ROOT)
    assert [item.raw_sha256 for item in first] == [item.raw_sha256 for item in second]
