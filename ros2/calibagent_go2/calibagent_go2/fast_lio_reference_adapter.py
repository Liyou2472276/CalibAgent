"""FAST_LIO reference adapter for the P8 no-mocap deployment.

The adapter consumes the 20 Hz /Odometry stream and the fail-closed
/localization_health result exposed as /loc_health. It never invents covariance
or promotes estimator output to READY when the health signal is absent/stale.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any

from calibagent_go2.unitree_state_adapter import _boot_id

ODOMETRY_TOPIC = "/Odometry"
LOCALIZATION_HEALTH_TOPIC = "/loc_health"
INDEPENDENT_REFERENCE_POSE_TOPIC = "/calibagent/p8/independent_reference_pose"
REFERENCE_STATE_TOPIC = "/calibagent/p8/reference_state"


@dataclass(frozen=True)
class ReferenceProjection:
    source_timestamp_ns: int
    source_sec: int
    source_nanosec: int
    receive_timestamp_ns: int
    receive_monotonic_ns: int
    frame_id: str
    child_frame_id: str
    x: float
    y: float
    yaw: float
    covariance_se2: tuple[float, ...]
    tracking_state: str
    valid: bool
    reason_codes: tuple[str, ...]


def parse_localization_health(value: str) -> tuple[bool, str]:
    head, separator, detail = value.strip().partition("|")
    if not separator or head not in {"READY", "NOT_READY"} or not detail:
        return False, "MALFORMED"
    return head == "READY", detail


def covariance_se2(covariance: Any) -> tuple[float, ...]:
    values = tuple(float(value) for value in covariance)
    if len(values) != 36:
        raise ValueError("Odometry pose covariance must contain 36 values")
    indices = (0, 1, 5, 6, 7, 11, 30, 31, 35)
    return tuple(values[index] for index in indices)


def quaternion_yaw(orientation: Any) -> float:
    x = float(orientation.x)
    y = float(orientation.y)
    z = float(orientation.z)
    w = float(orientation.w)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def project_reference(
    odometry: Any,
    *,
    receive_timestamp_ns: int,
    receive_monotonic_ns: int,
    now_monotonic_ns: int,
    health_value: str,
    health_receive_monotonic_ns: int,
    expected_frame_id: str = "map",
    expected_child_frame_id: str = "base_link",
    maximum_odom_age_ms: float = 150.0,
    maximum_health_age_ms: float = 150.0,
    maximum_source_receive_skew_ms: float = 120.0,
) -> ReferenceProjection:
    if now_monotonic_ns < receive_monotonic_ns:
        raise ValueError("observation time precedes odometry receive time")
    sec = int(odometry.header.stamp.sec)
    nanosec = int(odometry.header.stamp.nanosec)
    timestamp_valid = sec >= 0 and 0 <= nanosec < 1_000_000_000
    source_timestamp_ns = sec * 1_000_000_000 + nanosec if timestamp_valid else 0
    frame_id = str(odometry.header.frame_id)
    child_frame_id = str(odometry.child_frame_id)
    position = odometry.pose.pose.position
    orientation = odometry.pose.pose.orientation
    x = float(position.x)
    y = float(position.y)
    yaw = quaternion_yaw(orientation)
    try:
        covariance = covariance_se2(odometry.pose.covariance)
    except ValueError:
        covariance = (math.nan,) * 9
    ready, health_detail = parse_localization_health(health_value)
    odom_age_ms = (now_monotonic_ns - receive_monotonic_ns) / 1_000_000.0
    if (
        health_receive_monotonic_ns <= 0
        or now_monotonic_ns < health_receive_monotonic_ns
    ):
        health_age_ms = math.inf
    else:
        health_age_ms = (
            now_monotonic_ns - health_receive_monotonic_ns
        ) / 1_000_000.0
    source_skew_ms = (
        abs(receive_timestamp_ns - source_timestamp_ns) / 1_000_000.0
        if source_timestamp_ns
        else math.inf
    )
    reasons = set()
    if not timestamp_valid:
        reasons.add("REFERENCE_SOURCE_TIMESTAMP_INVALID")
    if frame_id != expected_frame_id:
        reasons.add("REFERENCE_FRAME_MISMATCH")
    if child_frame_id != expected_child_frame_id:
        reasons.add("REFERENCE_CHILD_FRAME_MISMATCH")
    if odom_age_ms > maximum_odom_age_ms:
        reasons.add("REFERENCE_ODOMETRY_STALE")
    if health_age_ms > maximum_health_age_ms:
        reasons.add("LOCALIZATION_HEALTH_STALE")
    if not ready:
        reasons.add("LOCALIZATION_NOT_READY")
    if source_skew_ms > maximum_source_receive_skew_ms:
        reasons.add("REFERENCE_CLOCK_SKEW")
    finite = all(math.isfinite(value) for value in (x, y, yaw, *covariance))
    if not finite:
        reasons.add("REFERENCE_NONFINITE")
    if (
        not finite
        or covariance[0] <= 0.0
        or covariance[4] <= 0.0
        or covariance[8] <= 0.0
    ):
        reasons.add("REFERENCE_COVARIANCE_UNCOMMISSIONED")
    return ReferenceProjection(
        source_timestamp_ns=source_timestamp_ns,
        source_sec=sec if timestamp_valid else 0,
        source_nanosec=nanosec if timestamp_valid else 0,
        receive_timestamp_ns=receive_timestamp_ns,
        receive_monotonic_ns=receive_monotonic_ns,
        frame_id=frame_id,
        child_frame_id=child_frame_id,
        x=x,
        y=y,
        yaw=yaw,
        covariance_se2=covariance,
        tracking_state="TRACKING" if ready else f"NOT_READY:{health_detail}",
        valid=not reasons,
        reason_codes=tuple(sorted(reasons)),
    )


def create_fast_lio_reference_adapter() -> Any:
    from calibagent_p8_msgs.msg import ReferenceState
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    reliable_qos = QoSProfile(
        depth=20,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )
    output_qos = QoSProfile(
        depth=5,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )

    class FastLioReferenceAdapter(Node):
        def __init__(self) -> None:
            super().__init__("p8_fast_lio_reference_adapter")
            self.boot_id = _boot_id()
            self.health_value = ""
            self.health_receive_monotonic_ns = 0
            self.expected_frame_id = str(
                self.declare_parameter("expected_frame_id", "map").value
            )
            self.expected_child_frame_id = str(
                self.declare_parameter("expected_child_frame_id", "base_link").value
            )
            self.reference_publisher = self.create_publisher(
                ReferenceState, REFERENCE_STATE_TOPIC, output_qos
            )
            self.pose_publisher = self.create_publisher(
                PoseWithCovarianceStamped,
                INDEPENDENT_REFERENCE_POSE_TOPIC,
                output_qos,
            )
            self.create_subscription(
                String,
                LOCALIZATION_HEALTH_TOPIC,
                self.on_health,
                reliable_qos,
            )
            self.create_subscription(
                Odometry,
                ODOMETRY_TOPIC,
                self.on_odometry,
                reliable_qos,
            )

        def on_health(self, message: Any) -> None:
            self.health_value = str(message.data)
            self.health_receive_monotonic_ns = time.monotonic_ns()

        def on_odometry(self, message: Any) -> None:
            receive_timestamp_ns = time.time_ns()
            receive_monotonic_ns = time.monotonic_ns()
            view = project_reference(
                message,
                receive_timestamp_ns=receive_timestamp_ns,
                receive_monotonic_ns=receive_monotonic_ns,
                now_monotonic_ns=time.monotonic_ns(),
                health_value=self.health_value,
                health_receive_monotonic_ns=self.health_receive_monotonic_ns,
                expected_frame_id=self.expected_frame_id,
                expected_child_frame_id=self.expected_child_frame_id,
            )
            pose_output = PoseWithCovarianceStamped()
            pose_output.header = message.header
            pose_output.pose = message.pose
            self.pose_publisher.publish(pose_output)

            output = ReferenceState()
            output.source_stamp.sec = view.source_sec
            output.source_stamp.nanosec = view.source_nanosec
            output.source_timestamp_ns = view.source_timestamp_ns
            output.receive_timestamp_ns = view.receive_timestamp_ns
            output.receive_monotonic_ns = view.receive_monotonic_ns
            output.boot_id = self.boot_id
            output.frame_id = view.frame_id
            output.child_frame_id = view.child_frame_id
            output.x = view.x
            output.y = view.y
            output.yaw = view.yaw
            output.covariance_se2 = list(view.covariance_se2)
            output.tracking_state = view.tracking_state
            output.valid = view.valid
            output.reason_codes = list(view.reason_codes)
            self.reference_publisher.publish(output)

    return FastLioReferenceAdapter()


def main() -> None:
    import rclpy

    rclpy.init()
    node = create_fast_lio_reference_adapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
