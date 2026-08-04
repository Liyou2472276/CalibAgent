# ADR-003: Freeze P8 command boundaries and single-writer ownership

- Status: Accepted
- Date: 2026-08-04
- Phase: P8 / S0

## Decision

P8 uses five distinct command representations. They may share the numeric
ordering `[vx, vy, wz]`, but their meanings and owners are different:

1. `planned` is selected by a frozen method or produced by the shared waypoint
   controller. It has not passed live safety checks.
2. `candidate` is the controller output after inverse compensation, feedback,
   slew, and controller interlocks. `B0_raw` skips inverse compensation and
   velocity feedback but still passes through the shared slew and interlocks.
3. `model_input` is the logical command accepted by the project safety port.
   During a calibration measure window it is constant and is the only command
   that may be paired with a reference observation for a posterior update.
4. `wire_command` is produced by the independent relay after the configured
   R1 transform and final amplitude, slew, horizon, lease, and freshness
   checks. It is the only command that the vendor adapter may transmit.
5. `actuation_receipt` identifies what boundary was actually acknowledged. A
   publish echo is not a controller-apply acknowledgement and must say so.

The runner may only submit typed proposals. It cannot publish a vendor command,
renew its own arm lease, write a successful receipt, or bypass the safety port.
The independent relay is the sole writer to the vendor command endpoint and
gives zero, disarm, and latched abort higher priority than nonzero traffic.
The thin vendor adapter cannot infer or silently change units, axes, QoS, gait,
control mode, or acknowledgement semantics.

R1 command gain/coupling is applied exactly once between `model_input` and
`wire_command`. NAV uses the identity transform. SHIFT detector, model, planner,
and exported model input never observe the post-R1 command unless the protocol
explicitly records it as a separate wire-boundary field. A transform proof and
the pre/post values are retained for every transmitted nonzero command.

Every boundary transition is bound to the same attempt identity, monotonic
sequence, lease deadline, frozen configuration, safety decision, and durable
artifact hashes. Unknown, stale, non-finite, duplicate, out-of-order, or
unacknowledged values fail closed to zero and a typed terminal state.

## Consequences

ROS topics and vendor SDK calls remain outside `calibagent.core`, measurement,
and evaluation modules. Fake and replay implementations exercise the same
typed boundaries. Tests must prove that there is one vendor-command writer,
R1 cannot leak upstream or run twice, model updates use only accepted measure
commands, an echo cannot masquerade as an apply acknowledgement, and every
fault path reaches zero without depending on the model, planner, Python runner,
or writable storage.
