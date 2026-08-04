# ADR-003: Freeze P8 command boundaries and single-writer ownership

- Status: Accepted
- Date: 2026-08-04
- Phase: P8 / S4

## Decision

P8 keeps the following command representations distinct, even though every
numeric vector uses the ordering `[vx, vy, wz]`:

1. `planned` is the selected protocol command before live safety checks.
2. `candidate` includes controller compensation, feedback, slew, and controller
   interlocks. The `B0_raw` ablation skips compensation and feedback only.
3. `model_input` is the logical command accepted by `P8SafetyPort`; it is the
   command recorded in `RawTrialData.command` and used by the scientific model.
4. `post_transform` is exactly `A @ model_input`, where the frozen R1 matrix is
   finite, invertible, hash-bound, and applied exactly once.
5. `transmitted` is the command that passes the relay's independent amplitude,
   norm, coupled-load, wire-slew, projected-workspace, freshness, sequence,
   identity, and lease checks.
6. `ack/effective` records the bridge or controller acknowledgement semantics
   explicitly; a publish echo is never described as controller application.

The Python runner can submit only typed logical proposals. The independent
relay/watchdog is the sole vendor-command writer, owns wire history, and gives
zero, disarm, E-stop, expired lease, and latched abort priority over nonzero
traffic. Every relay rejection transmits zero and latches the typed fault. The
runner records the same rejection and does not invent a second safety verdict.

R1 is invisible to the model, planner, detector, and SHIFT policy. Its activation
or restore is atomic and allowed only while motion is inhibited, zero is
confirmed, and the watchdog is disarmed. NAV uses identity. Every transmitted
nonzero packet binds the attempt identity, authorization, lease, boot ID,
monotonic sequence, transform hash, and remaining equivalent-motion horizon.

Trials that deliberately disable posterior updates still record and validate
their observation, then transition directly from `VALIDATE` to `DECIDE` via
`OBSERVATION_RECORDED_NO_UPDATE`; they do not fabricate a model update.

## Consequences

`RawTrialData.command` always means pre-R1 `model_input`. Post-transform,
transmitted, and acknowledgement values remain evidence-only fields. Python
logical history cannot substitute for relay wire history, and a single-tick
limit check cannot substitute for full-horizon workspace preauthorization.
Tests must prove R1 non-leakage, fail-closed latch/reset behavior, exact no-update
state semantics, and priority-zero behavior for at least 100 fault vectors.
