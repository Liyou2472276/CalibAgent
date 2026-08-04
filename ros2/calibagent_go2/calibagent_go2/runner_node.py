"""ROS runner glue; construction is explicit and never occurs at import time."""

from __future__ import annotations


def main() -> None:
    try:
        import rclpy  # type: ignore[import-not-found]
    except ImportError as error:
        raise RuntimeError("calibagent_go2 runner requires the frozen robot ROS image") from error
    rclpy.init()
    node = rclpy.create_node("calibagent_p8_runner_glue")
    node.declare_parameter("motion_enabled", False)
    try:
        if bool(node.get_parameter("motion_enabled").value):
            raise RuntimeError("motion is authorized only through the signed P8 runner CLI")
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
