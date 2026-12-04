"""Sequence simulated sticker application on the stock Gazebo wall."""

import argparse
import json
import math
from pathlib import Path
import sys
from time import monotonic

from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import VehicleLocalPosition
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.utilities import remove_ros_args


def along_approach(point, yaw, distance):
    """Offset a target along its horizontal tool heading."""
    x, y, z = point
    return x + distance * math.cos(yaw), y + distance * math.sin(yaw), z


def load_points(path):
    points = json.loads(Path(path).read_text())
    if not isinstance(points, list) or not points:
        raise ValueError("Expected a nonempty JSON list of [x, y, z] points")
    targets = []
    for point in points:
        if (
            not isinstance(point, list) or len(point) not in (3, 4)
            or any(type(value) not in (int, float) or not math.isfinite(value)
                   for value in point)
        ):
            raise ValueError("Expected [x, y, z] or [x, y, z, yaw_deg] with finite numbers")
        x, y, z = point[:3]
        yaw_deg = point[3] if len(point) == 4 else 0.0
        targets.append(((x, y, z), math.radians(math.remainder(yaw_deg, 360.0))))
    return targets


class StickerRoutine(Node):
    def __init__(self):
        super().__init__("sticker_routine")
        self.target = self.create_publisher(
            PoseStamped, "/x650/end_effector/target_pose", 10
        )
        self.create_subscription(
            VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1",
            self.on_position, qos_profile_sensor_data,
        )
        self.create_subscription(
            PoseStamped, "/x650/end_effector/base_setpoint", self.on_base, 10
        )
        self.position = None
        self.base = None
        self.position_time = self.base_time = -math.inf

    def on_position(self, msg):
        self.position = msg
        self.position_time = monotonic()

    def on_base(self, msg):
        self.base = msg.pose.position
        self.base_time = monotonic()

    def send(self, point, yaw):
        msg = PoseStamped()
        msg.header.frame_id = "world"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = point
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        self.target.publish(msg)

    def feedback_ready(self, now):
        p = self.position
        return (
            p is not None and now - self.position_time < 1.0
            and p.xy_valid and p.z_valid and p.v_xy_valid and p.v_z_valid
            and p.heading_good_for_control and math.isfinite(p.heading)
        )

    def run_phase(self, name, point, *, yaw=0.0, tolerance=0.12, press=False):
        self.get_logger().info(name)
        self.base = None
        start = monotonic()
        self.send(point, yaw)
        settled = None
        while rclpy.ok() and monotonic() - start < (3.0 if press else 45.0):
            rclpy.spin_once(self, timeout_sec=0.1)
            now = monotonic()
            if not self.feedback_ready(now):
                raise RuntimeError(f"{name}: lost valid PX4 position feedback")
            if self.base is None or now - self.base_time > 1.0:
                settled = None
                continue
            if press:
                # Contact can prevent the vehicle from reaching the overtravel
                # setpoint, so use a bounded dwell instead of a position gate.
                if now - start >= 2.0:
                    return
                continue
            p, b = self.position, self.base
            error = math.dist((p.x, -p.y, -p.z), (b.x, b.y, b.z))
            yaw_error = abs(math.remainder(yaw + p.heading, math.tau))
            if (error <= tolerance and yaw_error < math.radians(5.0)
                    and math.hypot(p.vx, p.vy, p.vz) < 0.15):
                if settled is None:
                    settled = now
                elif now - settled >= 0.75:
                    return
            else:
                settled = None
        raise RuntimeError(f"{name}: timed out")

    def execute(self, points):
        deadline = monotonic() + 15.0
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            now = monotonic()
            if self.target.get_subscription_count() and self.feedback_ready(now):
                break
            if now >= deadline:
                raise RuntimeError("Waiting for pose controller and valid PX4 position")

        # Preserve base XY and convert the current NED heading to Gazebo yaw.
        p = self.position
        climb_yaw = -p.heading
        climb_tip = along_approach(
            (p.x, -p.y, max(2.0, -p.z - 0.1)), climb_yaw, 0.65
        )
        self.run_phase("Climb to transit height", climb_tip, yaw=climb_yaw)
        for index, (point, yaw) in enumerate(points, start=1):
            retreat = along_approach(point, yaw, -1.0)
            approach = along_approach(point, yaw, -0.06)
            press = along_approach(point, yaw, 0.02)
            try:
                self.run_phase(f"Point {index}: transit to standoff", retreat, yaw=yaw)
                self.run_phase(f"Point {index}: approach", approach, yaw=yaw, tolerance=0.04)
                self.run_phase(f"Point {index}: press", press, yaw=yaw, press=True)
                self.run_phase(f"Point {index}: retract and settle", retreat, yaw=yaw)
            except (RuntimeError, KeyboardInterrupt):
                if rclpy.ok():
                    self.send(retreat, yaw)
                    # Give DDS time to hand the retreat target to the controller.
                    until = monotonic() + 0.5
                    while monotonic() < until:
                        rclpy.spin_once(self, timeout_sec=0.1)
                raise
        self.get_logger().info("Sequence complete. Holding at the final standoff.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("points", help="JSON file of [x, y, z, optional yaw_deg] points")
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    try:
        points = load_points(args.points)
    except (OSError, ValueError) as error:
        parser.error(str(error))

    # Handle Ctrl+C in the routine while ROS is still available for retreat.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = StickerRoutine()
    try:
        node.execute(points)
    except (RuntimeError, KeyboardInterrupt) as error:
        node.get_logger().error(str(error) or "Sequence interrupted")
        raise SystemExit(1) from None
    finally:
        node.destroy_node()
        rclpy.shutdown()
