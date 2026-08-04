from dataclasses import dataclass, replace

import pytest
from calibagent_go2.reference_gateway import project_reference
from calibagent_go2.state_gateway import RecorderStatusView, RobotHealthView, project_health


@dataclass
class Reference:
    source_timestamp_ns: int = 10
    receive_timestamp_ns: int = 20
    receive_monotonic_ns: int = 30
    frame_id: str = "reference"
    child_frame_id: str = "base"
    x: float = 1.0
    y: float = 2.0
    yaw: float = 0.1
    covariance_se2: list = None
    tracking_state: str = "TRACKING"
    valid: bool = True

    def __post_init__(self):
        if self.covariance_se2 is None:
            self.covariance_se2 = [0.1] * 9


def health():
    return RobotHealthView(
        10, 20, 30, 1.0, 2.0, 3.0, 4.0, 5.0,
        0.1, 0.2, 0.3, 0.25, (0.1, 0.0, 0.0), (1.0, 2.0, 0.1), True,
        0.8, 28.0, 42.0, "mode", "gait", True, True, True, True, True, False,
        (), (), (),
    )


def test_reference_and_state_projection_preserve_independent_timestamps():
    reference = project_reference(Reference())
    assert reference.pose_se2 == (1.0, 2.0, 0.1)
    onboard, robot_health = project_health(
        health(), RecorderStatusView(31, True, True), maximum_cut_skew_ns=1
    )
    assert onboard.monotonic_ns == 30
    assert robot_health.recorder_ready
    assert robot_health.bms_age_ms == 3.0


def test_invalid_reference_nonfinite_state_or_cross_cut_fails_closed():
    with pytest.raises(RuntimeError, match="reference"):
        project_reference(Reference(valid=False))
    with pytest.raises(RuntimeError, match="one allowed cut"):
        project_health(health(), RecorderStatusView(50, True, True), maximum_cut_skew_ns=1)
    with pytest.raises(RuntimeError, match="non-finite"):
        project_health(
            replace(health(), state_finite=False),
            RecorderStatusView(30, True, True),
            maximum_cut_skew_ns=0,
        )
