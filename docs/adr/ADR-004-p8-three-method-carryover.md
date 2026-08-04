# ADR-004: Use the attainable three-method carryover bound

- Status: Accepted
- Date: 2026-08-04
- Phase: P8 / S6

## Context

P8-SHIFT has three methods and exactly 20 CONFIRM blocks per shift. Every row
must be a permutation, every method must occupy every position 6 or 7 times,
and the original draft also required all six directed adjacent pairs to differ
in count by at most one.

Those constraints have no joint solution. Exhaustive enumeration of the six
possible row permutations and all nonnegative multiplicity vectors summing to
20 finds no vector satisfying both bounds. The contradiction is structural,
not seed-dependent. Five DEV rows do admit both bounds.

## Decision

For the exact three-method, 20-row CONFIRM design, retain position imbalance at
most one and freeze directed predecessor imbalance at the attainable minimum
of two. DEV remains at one. The generator is deterministic and the validator
uses this exception only when `method_count == 3` and `row_count % 6 == 2`.
Every other Williams/near-balanced schedule retains the bound of one.

## Consequences

The SHIFT randomization audit reports the six directed counts explicitly and
must show maximum minus minimum equal to at most two. It may not describe this
as satisfying the superseded bound of one. Seeds cannot change the threshold,
and the four shift namespaces still receive independently permuted schedules.
