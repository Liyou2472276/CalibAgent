from dataclasses import replace

import pytest
from calibagent_go2.command_driver import PacketView, TelemetryView, correlate_telemetry


def packet():
    return PacketView("boot", 7, 100, (0.1, -0.1, 0.2), "lease", 1000)


def telemetry():
    return TelemetryView(
        "boot",
        7,
        100,
        110,
        120,
        False,
        0,
        (0.1, -0.1, 0.2),
        (0.09, -0.1, 0.2),
        (0.09, -0.1, 0.2),
        (0.0, 0.0, 0.0),
        "IDENTITY",
        "a" * 64,
        True,
        (),
    )


def test_telemetry_projection_preserves_pre_and_post_transform_boundary():
    receipt = correlate_telemetry(packet(), telemetry())
    assert receipt.logical_command == packet().logical
    assert receipt.post_transform_command == (0.09, -0.1, 0.2)
    assert receipt.ack_command is None


@pytest.mark.parametrize(
    "bad",
    [
        lambda value: replace(value, boot_id="other"),
        lambda value: replace(value, logical=(0.2, 0.0, 0.0)),
        lambda value: replace(value, relay_receive_monotonic_ns=90),
        lambda value: replace(value, ack_monotonic_ns=1),
        lambda value: replace(value, post_transform=(float("nan"), 0.0, 0.0)),
    ],
)
def test_telemetry_mismatch_nonfinite_or_invented_ack_fails_closed(bad):
    with pytest.raises(RuntimeError):
        correlate_telemetry(packet(), bad(telemetry()))


def test_available_ack_must_follow_publish():
    accepted = replace(
        telemetry(), ack_available=True, ack_monotonic_ns=130, ack=(0.09, -0.1, 0.2)
    )
    assert correlate_telemetry(packet(), accepted).ack_monotonic_ns == 130
    with pytest.raises(RuntimeError, match="precedes"):
        correlate_telemetry(packet(), replace(accepted, ack_monotonic_ns=119))
