"""Read-only Unitree Go2 state adapter with fail-closed field semantics.

The wire layout is pinned to unitreerobotics/unitree_ros2 commit
3ff13ea08ec619496c2651fd21b172f7958dd5a5. This adapter never publishes a
motion command. Fields absent from that contract remain explicitly unavailable.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

UNITREE_ROS2_COMMIT = "3ff13ea08ec619496c2651fd21b172f7958dd5a5"
UNITREE_ROS2_URL = "https://github.com/unitreerobotics/unitree_ros2"
LOW_STATE_TOPIC = "/lf/lowstate"
SPORT_STATE_TOPIC = "/lf/sportmodestate"
ROBOT_HEALTH_TOPIC = "/calibagent/p8/robot_health"
GO2_MOTOR_COUNT = 12


@dataclass(frozen=True)
class LowStateSample:
    receive_timestamp_ns: int
    receive_monotonic_ns: int
    serial_words: tuple[int, int]
    version_words: tuple[int, int]
    tick: int
    imu_values: tuple[float, ...]
    battery_ratio: float
    battery_voltage_v: float
    bms_status: int
    motor_temperatures_c: tuple[float, ...]
    motor_lost_counts: tuple[int, ...]


@dataclass(frozen=True)
class SportStateSample:
    source_timestamp_ns: int
    source_sec: int
    source_nanosec: int
    receive_timestamp_ns: int
    receive_monotonic_ns: int
    error_code: int
    imu_values: tuple[float, ...]
    roll: float
    pitch: float
    yaw: float
    yaw_rate: float
    base_height_m: float
    velocity: tuple[float, float, float]
    position: tuple[float, float, float]
    mode: int
    gait_id: int


@dataclass(frozen=True)
class RobotHealthProjection:
    source_timestamp_ns: int
    source_sec: int
    source_nanosec: int
    receive_timestamp_ns: int
    receive_monotonic_ns: int
    state_age_ms: float
    imu_age_ms: float
    bms_age_ms: float
    fault_age_ms: float
    network_age_ms: float
    roll: float
    pitch: float
    yaw_rate: float
    base_height_m: float
    velocity: tuple[float, float, float]
    position: tuple[float, float, float]
    onboard_pose_available: bool
    battery_ratio: float
    battery_voltage_v: float
    maximum_motor_temperature_c: float
    control_mode: str
    gait_id: str
    state_finite: bool
    imu_valid: bool
    bms_valid: bool
    network_ok: bool
    physical_estop_ready: bool
    collision_detected: bool
    motor_faults: tuple[str, ...]
    bms_faults: tuple[str, ...]
    reason_codes: tuple[str, ...]


def _values(sequence: Any) -> tuple[float, ...]:
    return tuple(float(value) for value in sequence)


def sample_low_state(
    message: Any, *, receive_timestamp_ns: int, receive_monotonic_ns: int
) -> LowStateSample:
    motors = tuple(message.motor_state[:GO2_MOTOR_COUNT])
    imu = message.imu_state
    return LowStateSample(
        receive_timestamp_ns=receive_timestamp_ns,
        receive_monotonic_ns=receive_monotonic_ns,
        serial_words=tuple(int(value) for value in message.sn),
        version_words=tuple(int(value) for value in message.version),
        tick=int(message.tick),
        imu_values=(
            *_values(imu.quaternion),
            *_values(imu.gyroscope),
            *_values(imu.accelerometer),
            *_values(imu.rpy),
            float(imu.temperature),
        ),
        battery_ratio=float(message.bms_state.soc) / 100.0,
        battery_voltage_v=float(message.power_v),
        bms_status=int(message.bms_state.status),
        motor_temperatures_c=tuple(float(motor.temperature) for motor in motors),
        motor_lost_counts=tuple(int(motor.lost) for motor in motors),
    )


def sample_sport_state(
    message: Any, *, receive_timestamp_ns: int, receive_monotonic_ns: int
) -> SportStateSample:
    sec = int(message.stamp.sec)
    nanosec = int(message.stamp.nanosec)
    timestamp_valid = sec >= 0 and 0 <= nanosec < 1_000_000_000
    source_timestamp_ns = sec * 1_000_000_000 + nanosec if timestamp_valid else 0
    imu = message.imu_state
    rpy = _values(imu.rpy)
    return SportStateSample(
        source_timestamp_ns=source_timestamp_ns,
        source_sec=sec if timestamp_valid else 0,
        source_nanosec=nanosec if timestamp_valid else 0,
        receive_timestamp_ns=receive_timestamp_ns,
        receive_monotonic_ns=receive_monotonic_ns,
        error_code=int(message.error_code),
        imu_values=(
            *_values(imu.quaternion),
            *_values(imu.gyroscope),
            *_values(imu.accelerometer),
            *rpy,
            float(imu.temperature),
        ),
        roll=rpy[0],
        pitch=rpy[1],
        yaw=rpy[2],
        yaw_rate=float(message.yaw_speed),
        base_height_m=float(message.body_height),
        velocity=tuple(float(value) for value in message.velocity),
        position=tuple(float(value) for value in message.position),
        mode=int(message.mode),
        gait_id=int(message.gait_type),
    )


def project_robot_health(
    sport: SportStateSample,
    low: LowStateSample,
    *,
    now_monotonic_ns: int,
    state_max_age_ms: float = 100.0,
    bms_max_age_ms: float = 250.0,
) -> RobotHealthProjection:
    if now_monotonic_ns < max(sport.receive_monotonic_ns, low.receive_monotonic_ns):
        raise ValueError("monotonic observation time precedes a state sample")
    state_age_ms = (now_monotonic_ns - sport.receive_monotonic_ns) / 1_000_000.0
    low_age_ms = (now_monotonic_ns - low.receive_monotonic_ns) / 1_000_000.0
    finite_values = (
        sport.roll,
        sport.pitch,
        sport.yaw,
        sport.yaw_rate,
        sport.base_height_m,
        *sport.velocity,
        *sport.position,
        *sport.imu_values,
        *low.imu_values,
        low.battery_ratio,
        low.battery_voltage_v,
        *low.motor_temperatures_c,
    )
    state_finite = all(math.isfinite(value) for value in finite_values)
    imu_valid = (
        state_finite
        and state_age_ms <= state_max_age_ms
        and sport.source_timestamp_ns > 0
    )
    bms_valid = (
        state_finite
        and low_age_ms <= bms_max_age_ms
        and 0.0 <= low.battery_ratio <= 1.0
        and low.battery_voltage_v > 0.0
        and low.bms_status == 0
    )
    motor_faults = tuple(
        f"MOTOR_{index}_LOST_{lost}"
        for index, lost in enumerate(low.motor_lost_counts)
        if lost != 0
    )
    bms_faults = (
        () if low.bms_status == 0 else (f"BMS_STATUS_UNMAPPED_{low.bms_status}",)
    )
    reasons = set()
    if not state_finite:
        reasons.add("UNITREE_STATE_NONFINITE")
    if state_age_ms > state_max_age_ms:
        reasons.add("UNITREE_SPORT_STATE_STALE")
    if low_age_ms > bms_max_age_ms:
        reasons.add("UNITREE_LOW_STATE_STALE")
    if sport.source_timestamp_ns == 0:
        reasons.add("UNITREE_SOURCE_TIMESTAMP_INVALID")
    if sport.error_code != 0:
        reasons.add(f"UNITREE_SPORT_ERROR_{sport.error_code}")
    if low.serial_words == (0, 0):
        reasons.add("ROBOT_SERIAL_UNAVAILABLE")
    if low.version_words == (0, 0):
        reasons.add("FIRMWARE_VERSION_UNAVAILABLE")
    reasons.update(motor_faults)
    reasons.update(bms_faults)
    # Fresh DDS traffic cannot stand in for independent safety inputs.
    reasons.update(
        {
            "COLLISION_SIGNAL_NOT_COMMISSIONED",
            "NETWORK_DIAGNOSTICS_NOT_COMMISSIONED",
            "PHYSICAL_ESTOP_NOT_COMMISSIONED",
        }
    )
    pose = (sport.position[0], sport.position[1], sport.yaw)
    return RobotHealthProjection(
        source_timestamp_ns=sport.source_timestamp_ns,
        source_sec=sport.source_sec,
        source_nanosec=sport.source_nanosec,
        receive_timestamp_ns=sport.receive_timestamp_ns,
        receive_monotonic_ns=sport.receive_monotonic_ns,
        state_age_ms=state_age_ms,
        imu_age_ms=state_age_ms,
        bms_age_ms=low_age_ms,
        fault_age_ms=low_age_ms,
        network_age_ms=max(state_age_ms, low_age_ms),
        roll=sport.roll,
        pitch=sport.pitch,
        yaw_rate=sport.yaw_rate,
        base_height_m=sport.base_height_m,
        velocity=sport.velocity,
        position=pose,
        onboard_pose_available=all(math.isfinite(value) for value in pose),
        battery_ratio=low.battery_ratio,
        battery_voltage_v=low.battery_voltage_v,
        maximum_motor_temperature_c=max(low.motor_temperatures_c, default=math.nan),
        control_mode=f"unitree_mode_{sport.mode}",
        gait_id=f"unitree_gait_{sport.gait_id}",
        state_finite=state_finite,
        imu_valid=imu_valid,
        bms_valid=bms_valid,
        network_ok=False,
        physical_estop_ready=False,
        collision_detected=False,
        motor_faults=motor_faults,
        bms_faults=bms_faults,
        reason_codes=tuple(sorted(reasons)),
    )


def _boot_id() -> str:
    value = Path("/proc/sys/kernel/random/boot_id").read_text(encoding="ascii").strip()
    if not value:
        raise RuntimeError("Linux boot ID is unavailable")
    return value


def create_unitree_state_adapter() -> Any:
    from calibagent_p8_msgs.msg import RobotHealth
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from unitree_go.msg import LowState, SportModeState

    state_qos = QoSProfile(
        depth=5,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )

    class UnitreeStateAdapter(Node):
        def __init__(self) -> None:
            super().__init__("p8_unitree_state_adapter")
            self.boot_id = _boot_id()
            self.low_sample = None
            self.publisher = self.create_publisher(
                RobotHealth, ROBOT_HEALTH_TOPIC, state_qos
            )
            self.create_subscription(LowState, LOW_STATE_TOPIC, self.on_low, state_qos)
            self.create_subscription(
                SportModeState, SPORT_STATE_TOPIC, self.on_sport, state_qos
            )

        def on_low(self, message: Any) -> None:
            self.low_sample = sample_low_state(
                message,
                receive_timestamp_ns=time.time_ns(),
                receive_monotonic_ns=time.monotonic_ns(),
            )

        def on_sport(self, message: Any) -> None:
            if self.low_sample is None:
                return
            sport = sample_sport_state(
                message,
                receive_timestamp_ns=time.time_ns(),
                receive_monotonic_ns=time.monotonic_ns(),
            )
            view = project_robot_health(
                sport, self.low_sample, now_monotonic_ns=time.monotonic_ns()
            )
            output = RobotHealth()
            output.source_stamp.sec = view.source_sec
            output.source_stamp.nanosec = view.source_nanosec
            output.source_timestamp_ns = view.source_timestamp_ns
            output.receive_timestamp_ns = view.receive_timestamp_ns
            output.receive_monotonic_ns = view.receive_monotonic_ns
            output.boot_id = self.boot_id
            output.state_age_ms = view.state_age_ms
            output.imu_age_ms = view.imu_age_ms
            output.bms_age_ms = view.bms_age_ms
            output.fault_age_ms = view.fault_age_ms
            output.network_age_ms = view.network_age_ms
            output.roll = view.roll
            output.pitch = view.pitch
            output.yaw_rate = view.yaw_rate
            output.base_height_m = view.base_height_m
            output.body_velocity_vx = view.velocity[0]
            output.body_velocity_vy = view.velocity[1]
            output.body_velocity_wz = view.yaw_rate
            output.onboard_pose_x = view.position[0]
            output.onboard_pose_y = view.position[1]
            output.onboard_pose_yaw = view.position[2]
            output.onboard_pose_available = view.onboard_pose_available
            output.battery_ratio = view.battery_ratio
            output.battery_voltage_v = view.battery_voltage_v
            output.maximum_motor_temperature_c = view.maximum_motor_temperature_c
            output.control_mode = view.control_mode
            output.gait_id = view.gait_id
            output.state_finite = view.state_finite
            output.imu_valid = view.imu_valid
            output.bms_valid = view.bms_valid
            output.network_ok = view.network_ok
            output.physical_estop_ready = view.physical_estop_ready
            output.collision_detected = view.collision_detected
            output.motor_faults = list(view.motor_faults)
            output.bms_faults = list(view.bms_faults)
            output.reason_codes = list(view.reason_codes)
            self.publisher.publish(output)

    return UnitreeStateAdapter()


def main() -> None:
    import rclpy

    rclpy.init()
    node = create_unitree_state_adapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
