"""Deterministic P8 Williams/near-balanced schedules and unit registries."""

from __future__ import annotations

from collections import Counter
from collections.abc import Sequence
from dataclasses import dataclass
from itertools import pairwise, permutations
from typing import Literal

import numpy as np

from calibagent.hardware.go2.canonical import semantic_sha256
from calibagent.hardware.go2.methods import NAV_METHOD_IDS, SHIFT_METHOD_IDS

DatasetRole = Literal["DEV", "CONFIRM"]
SHIFT_IDS = (
    "R1_command_gain_coupling",
    "R2_payload_com",
    "R3_surface_friction",
    "R4_mixed_context",
)
MAPS = ("real_offset_slalom", "real_weighted_arc")


def _even_williams_indices(size: int) -> tuple[tuple[int, ...], ...]:
    if size < 2 or size % 2:
        raise ValueError("Williams size must be a positive even number")
    first = [0]
    for index in range(1, size):
        first.append((index + 1) // 2 if index % 2 else size - index // 2)
    return tuple(tuple((value + offset) % size for value in first) for offset in range(size))


def balanced_orders(labels: Sequence[str], row_count: int, seed: int) -> tuple[tuple[str, ...], ...]:
    if len(labels) != len(set(labels)) or len(labels) < 2 or row_count <= 0:
        raise ValueError("balanced schedule labels must be unique and row count positive")
    rng = np.random.default_rng(seed)
    label_order = [labels[index] for index in rng.permutation(len(labels))]
    if len(labels) % 2 == 0:
        base_indices = _even_williams_indices(len(labels))
        base = [tuple(label_order[index] for index in row) for row in base_indices]
    elif len(labels) == 3:
        base = list(permutations(label_order))
        rng.shuffle(base)
        if row_count % len(base) == 2:
            for left in range(len(base)):
                for right in range(left + 1, len(base)):
                    if all(
                        base[left][position] != base[right][position]
                        for position in range(len(labels))
                    ):
                        base[0], base[left] = base[left], base[0]
                        base[1], base[right] = base[right], base[1]
                        break
                else:
                    continue
                break
    else:
        raise ValueError("odd near-balanced schedules are frozen only for three methods")
    cycles, remainder = divmod(row_count, len(base))
    rows = base * cycles + base[:remainder]
    row_permutation = rng.permutation(len(rows))
    return tuple(rows[int(index)] for index in row_permutation)


def validate_balance(rows: Sequence[Sequence[str]], labels: Sequence[str]) -> None:
    if not rows or any(tuple(sorted(row)) != tuple(sorted(labels)) for row in rows):
        raise ValueError("schedule row is not a label permutation")
    position_counts = [Counter(row[position] for row in rows) for position in range(len(labels))]
    if any(
        max(count[label] for label in labels) - min(count[label] for label in labels) > 1
        for count in position_counts
    ):
        raise ValueError("schedule position imbalance exceeds one")
    pairs = Counter(pair for row in rows for pair in pairwise(row))
    expected_pairs = [(left, right) for left in labels for right in labels if left != right]
    values = [pairs[pair] for pair in expected_pairs]
    maximum_pair_imbalance = 2 if len(labels) == 3 and len(rows) % 6 == 2 else 1
    if max(values) - min(values) > maximum_pair_imbalance:
        raise ValueError(
            "schedule ordered-predecessor imbalance exceeds the attainable frozen limit"
        )


@dataclass(frozen=True)
class ScheduleRow:
    dataset_role: DatasetRole
    run_id: str
    block_id: str
    shift_id: str
    robot_id: str
    date_slot: str
    method_position: int
    method_id: str
    map_order: tuple[str, ...]
    planned_unit_ids: tuple[str, ...]
    conditional_sentinel_unit_ids: tuple[str, ...]
    conditional_context_return_unit_ids: tuple[str, ...]
    planned_changeover_unit_ids: tuple[str, ...]
    conditional_changeover_recovery_unit_ids: tuple[str, ...]
    schedule_seed: int


def _nav_units(run_id: str, block_id: str, method_id: str) -> tuple[str, ...]:
    calibration = 0 if method_id == "B0_raw" else (30 if method_id == "B1_dense" else 12)
    prefix = f"NAV/{run_id}/{block_id}/{method_id}"
    return tuple(
        [f"{prefix}/CAL/{index:03d}" for index in range(1, calibration + 1)]
        + [f"{prefix}/VALID/{index:03d}" for index in range(1, 9)]
        + [f"{prefix}/MAP/{map_id}" for map_id in MAPS]
    )


def _context_returns(
    run_id: str, block_id: str, method_id: str, shift_id: str, maximum: int
) -> tuple[str, ...]:
    return tuple(
        f"AUX/{run_id}/{block_id}/{method_id}/{shift_id}/CONTEXT_RETURN/{index:04d}"
        for index in range(1, maximum + 1)
    )


def generate_nav_schedule(
    *,
    dataset_role: DatasetRole,
    run_id: str,
    robot_id: str,
    schedule_seed: int,
    maximum_context_returns: int,
) -> tuple[ScheduleRow, ...]:
    block_count = 5 if dataset_role == "DEV" else 30
    orders = balanced_orders(NAV_METHOD_IDS, block_count, schedule_seed)
    validate_balance(orders, NAV_METHOD_IDS)
    rows: list[ScheduleRow] = []
    for block_index, order in enumerate(orders, start=1):
        block_id = f"NAV_{dataset_role}_BLOCK_{block_index:02d}"
        for position, method_id in enumerate(order, start=1):
            canonical_index = NAV_METHOD_IDS.index(method_id)
            map_order = MAPS if (block_index + canonical_index) % 2 == 0 else MAPS[::-1]
            rows.append(
                ScheduleRow(
                    dataset_role,
                    run_id,
                    block_id,
                    "NOT_APPLICABLE",
                    robot_id,
                    f"DATE_SLOT_{block_index:02d}",
                    position,
                    method_id,
                    map_order,
                    _nav_units(run_id, block_id, method_id),
                    (),
                    _context_returns(
                        run_id, block_id, method_id, "NOT_APPLICABLE", maximum_context_returns
                    ),
                    (),
                    (),
                    schedule_seed,
                )
            )
    return tuple(rows)


def _shift_primary_units(
    run_id: str, shift_id: str, block_id: str, method_id: str
) -> tuple[str, ...]:
    prefix = f"SHIFT/{run_id}/{shift_id}/{block_id}/{method_id}"
    before_recovery = tuple(
        f"{prefix}/{stage}/{index:03d}"
        for stage, count in (("PRE_CAL", 12), ("PRE_MONITOR", 4), ("POST_MONITOR", 5))
        for index in range(1, count + 1)
    )
    recovery_and_validation = tuple(
        f"{prefix}/{stage}/{index:03d}"
        for index in range(1, 13)
        for stage in ("RECOVERY", "VALID")
    )
    return (*before_recovery, *recovery_and_validation)


def generate_shift_schedule(
    *,
    dataset_role: DatasetRole,
    run_id: str,
    robot_id: str,
    schedule_seed: int,
    maximum_verification_sets: int,
    maximum_context_returns: int,
    maximum_changeover_attempts: int,
) -> tuple[ScheduleRow, ...]:
    block_count = 5 if dataset_role == "DEV" else 20
    rows: list[ScheduleRow] = []
    for shift_index, shift_id in enumerate(SHIFT_IDS):
        orders = balanced_orders(SHIFT_METHOD_IDS, block_count, schedule_seed + shift_index)
        validate_balance(orders, SHIFT_METHOD_IDS)
        for block_index, order in enumerate(orders, start=1):
            block_id = f"{shift_id}_{dataset_role}_BLOCK_{block_index:02d}"
            for position, method_id in enumerate(order, start=1):
                prefix = f"SHIFT/{run_id}/{shift_id}/{block_id}/{method_id}"
                primary = _shift_primary_units(run_id, shift_id, block_id, method_id)
                sentinel = tuple(f"{prefix}/SENTINEL/SET_01/{index:02d}" for index in (1, 2))
                conditional = tuple(
                    f"{prefix}/SENTINEL/SET_{set_index:02d}/{index:02d}"
                    for set_index in range(2, maximum_verification_sets + 1)
                    for index in (1, 2)
                )
                rows.append(
                    ScheduleRow(
                        dataset_role,
                        run_id,
                        block_id,
                        shift_id,
                        robot_id,
                        f"{shift_id}/DATE_SLOT_{block_index:02d}",
                        position,
                        method_id,
                        (),
                        (*primary, *sentinel),
                        conditional,
                        _context_returns(
                            run_id, block_id, method_id, shift_id, maximum_context_returns
                        ),
                        (f"{prefix}/CHANGEOVER/APPLY", f"{prefix}/CHANGEOVER/RESTORE"),
                        tuple(
                            f"{prefix}/CHANGEOVER/RECOVERY/{index:04d}"
                            for index in range(1, maximum_changeover_attempts + 1)
                        ),
                        schedule_seed,
                    )
                )
    return tuple(rows)


@dataclass(frozen=True)
class ShiftDateOrderRow:
    dataset_role: DatasetRole
    run_id: str
    date_slot: str
    date_id: str
    in_day_ordinal: int
    shift_id: str
    schedule_seed: int


def generate_shift_date_order(
    *, dataset_role: DatasetRole, run_id: str, schedule_seed: int
) -> tuple[ShiftDateOrderRow, ...]:
    blocks = 5 if dataset_role == "DEV" else 20
    orders = balanced_orders(SHIFT_IDS, blocks, schedule_seed)
    validate_balance(orders, SHIFT_IDS)
    return tuple(
        ShiftDateOrderRow(
            dataset_role,
            run_id,
            f"DATE_SLOT_{block_index:02d}",
            f"DATE_{block_index:02d}",
            ordinal,
            shift_id,
            schedule_seed,
        )
        for block_index, order in enumerate(orders, start=1)
        for ordinal, shift_id in enumerate(order, start=1)
    )


def schedule_sha256(rows: Sequence[ScheduleRow | ShiftDateOrderRow]) -> str:
    return semantic_sha256(tuple(rows))
