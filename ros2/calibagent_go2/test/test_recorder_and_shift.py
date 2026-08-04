import pytest
from calibagent_go2.operator_shift_tool import ShiftMarkerView, validate_recorder_only_marker
from calibagent_go2.recorder_control import RecorderLifecycle
from calibagent_go2.unitree_state_adapter import (
    VendorContractUnavailable,
    create_unitree_state_adapter,
)


def test_recorder_segments_are_write_once_across_resume():
    recorder = RecorderLifecycle()
    recorder.begin("segment-1", "/bags/segment-1", 10)
    assert recorder.finish("segment-1", 20).output_uri == "/bags/segment-1"
    with pytest.raises(RuntimeError, match="old rosbag"):
        recorder.begin("segment-2", "/bags/segment-1", 30)
    with pytest.raises(RuntimeError, match="does not match"):
        recorder.finish("segment-2", 40)


def test_shift_marker_never_enters_detector_subscription_namespace():
    marker = ShiftMarkerView("changeover-1", "APPLY", "actuate", "a" * 64)
    validate_recorder_only_marker(marker, ("command", "prediction"))
    with pytest.raises(RuntimeError, match="leaks"):
        validate_recorder_only_marker(marker, ("command", "shift_id"))
    with pytest.raises(ValueError, match="kind"):
        validate_recorder_only_marker(
            ShiftMarkerView("changeover-1", "OTHER", "actuate", "a" * 64), ()
        )


def test_unpinned_unitree_vendor_adapter_is_explicitly_fail_closed():
    with pytest.raises(VendorContractUnavailable, match="S11"):
        create_unitree_state_adapter()
