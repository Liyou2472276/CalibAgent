from __future__ import annotations

from collections import Counter
from itertools import pairwise

import pytest

from calibagent.hardware.go2.methods import NAV_METHOD_IDS, SHIFT_METHOD_IDS
from calibagent.hardware.go2.schedule import (
    MAPS,
    SHIFT_IDS,
    balanced_orders,
    generate_nav_schedule,
    generate_shift_date_order,
    generate_shift_schedule,
    schedule_sha256,
    validate_balance,
)


@pytest.mark.parametrize(
    ("labels", "rows"),
    [
        (NAV_METHOD_IDS, 5),
        (NAV_METHOD_IDS, 30),
        (SHIFT_METHOD_IDS, 5),
        (SHIFT_METHOD_IDS, 20),
        (SHIFT_IDS, 5),
        (SHIFT_IDS, 20),
    ],
)
def test_williams_and_near_balanced_orders_pass_frozen_balance(labels, rows) -> None:
    result = balanced_orders(labels, rows, seed=1701)
    validate_balance(result, labels)

    assert len(result) == rows
    for position in range(len(labels)):
        counts = Counter(row[position] for row in result)
        assert max(counts.values()) - min(counts.values()) <= 1


def test_three_method_twenty_row_exception_is_explicitly_theoretical_optimum() -> None:
    rows = balanced_orders(SHIFT_METHOD_IDS, 20, seed=7)
    pairs = Counter(pair for row in rows for pair in pairwise(row))
    counts = [pairs[(left, right)] for left in SHIFT_METHOD_IDS for right in SHIFT_METHOD_IDS if left != right]

    assert max(counts) - min(counts) == 2


@pytest.mark.parametrize(
    ("role", "row_count", "planned"),
    [("DEV", 40, 910), ("CONFIRM", 240, 5460)],
)
def test_nav_schedule_has_exact_cardinality_map_pairing_and_context_registry(
    role, row_count, planned
) -> None:
    rows = generate_nav_schedule(
        dataset_role=role,
        run_id=f"NAV-{role}",
        robot_id="go2-fixture",
        schedule_seed=8006,
        maximum_context_returns=3,
    )

    assert len(rows) == row_count
    assert sum(len(row.planned_unit_ids) for row in rows) == planned
    assert all(len(row.conditional_context_return_unit_ids) == 3 for row in rows)
    assert all(row.shift_id == "NOT_APPLICABLE" for row in rows)
    assert all(not row.conditional_sentinel_unit_ids for row in rows)
    for method_id in NAV_METHOD_IDS:
        map_orders = Counter(row.map_order for row in rows if row.method_id == method_id)
        expected = {15} if role == "CONFIRM" else {2, 3}
        assert set(map_orders.values()) == expected
        assert set(map_orders) == {MAPS, MAPS[::-1]}


@pytest.mark.parametrize(
    ("role", "row_count", "primary", "sentinel"),
    [("DEV", 60, 2700, 120), ("CONFIRM", 240, 10800, 480)],
)
def test_shift_schedule_has_exact_primary_sentinel_and_changeover_counts(
    role, row_count, primary, sentinel
) -> None:
    rows = generate_shift_schedule(
        dataset_role=role,
        run_id=f"SHIFT-{role}",
        robot_id="go2-fixture",
        schedule_seed=1701,
        maximum_verification_sets=3,
        maximum_context_returns=2,
        maximum_changeover_attempts=4,
    )

    assert len(rows) == row_count
    assert sum(len(row.planned_unit_ids) - 2 for row in rows) == primary
    assert sum(2 for _ in rows) == sentinel
    assert all(len(row.planned_unit_ids) == 47 for row in rows)
    assert all(len(row.conditional_sentinel_unit_ids) == 4 for row in rows)
    assert all(len(row.planned_changeover_unit_ids) == 2 for row in rows)
    assert all(len(row.conditional_changeover_recovery_unit_ids) == 4 for row in rows)
    assert len({(row.shift_id, row.block_id, row.method_id) for row in rows}) == row_count


def test_shift_date_order_is_balanced_and_schedule_hash_is_deterministic() -> None:
    first = generate_shift_date_order(dataset_role="CONFIRM", run_id="run", schedule_seed=33)
    second = generate_shift_date_order(dataset_role="CONFIRM", run_id="run", schedule_seed=33)
    different = generate_shift_date_order(dataset_role="CONFIRM", run_id="run", schedule_seed=34)

    assert len(first) == 80
    assert schedule_sha256(first) == schedule_sha256(second)
    assert schedule_sha256(first) != schedule_sha256(different)
    assert all(1 <= row.in_day_ordinal <= 4 for row in first)


def test_schedule_generators_reject_invalid_design_domains() -> None:
    with pytest.raises(ValueError, match="three methods"):
        balanced_orders(("A", "B", "C", "D", "E"), 5, seed=1)
    with pytest.raises(ValueError, match="unique"):
        balanced_orders(("A", "A"), 2, seed=1)
    with pytest.raises(ValueError, match="permutation"):
        validate_balance((("A", "A"),), ("A", "B"))


def test_balance_validator_rejects_position_and_predecessor_bias() -> None:
    with pytest.raises(ValueError, match="position imbalance"):
        validate_balance((("A", "B"), ("A", "B")), ("A", "B"))
    rows = (("A", "B", "C"), ("B", "C", "A"), ("C", "A", "B")) * 2
    with pytest.raises(ValueError, match="predecessor imbalance"):
        validate_balance(rows, ("A", "B", "C"))
