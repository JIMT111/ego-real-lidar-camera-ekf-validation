#!/usr/bin/env python3
import argparse
import json
import math
import time
from pathlib import Path
from typing import Iterable, Tuple

import rclpy
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


Quat = Tuple[float, float, float, float]  # w, x, y, z


def finite(values: Iterable[float]) -> bool:
    return all(math.isfinite(float(v)) for v in values)


def q_normalize(q: Quat) -> Quat:
    n = math.sqrt(sum(v * v for v in q))
    if n <= 0.0 or not math.isfinite(n):
        return (1.0, 0.0, 0.0, 0.0)
    return tuple(v / n for v in q)  # type: ignore[return-value]


def q_mul(a: Quat, b: Quat) -> Quat:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def ned_frd_to_enu_flu_quat(q_ned_frd: Quat) -> Quat:
    q_enu_to_ned = (0.0, math.sqrt(0.5), math.sqrt(0.5), 0.0)
    q_frd_to_flu = (0.0, 1.0, 0.0, 0.0)
    return q_normalize(q_mul(q_mul(q_enu_to_ned, q_ned_frd), q_frd_to_flu))


class Bridge(Node):
    def __init__(self, args):
        super().__init__("px4_vehicle_odometry_to_ros_odom")
        self.args = args
        self.received = 0
        self.published = 0
        self.dropped = 0
        self.last_reason = "starting"
        self.start_wall = time.monotonic()
        self.summary_path = Path(args.summary)

        sub_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        pub_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.pub = self.create_publisher(Odometry, args.output_topic, pub_qos)
        self.extra_pub = None
        if args.extra_output_topic:
            self.extra_pub = self.create_publisher(Odometry, args.extra_output_topic, pub_qos)
        self.sub = self.create_subscription(VehicleOdometry, args.input_topic, self.on_msg, sub_qos)
        self.timer = self.create_timer(1.0, self.write_summary)
        self.origin = None

    def on_msg(self, msg: VehicleOdometry) -> None:
        self.received += 1
        try:
            out = self.convert(msg)
        except Exception as exc:
            self.dropped += 1
            self.last_reason = f"convert_error_{type(exc).__name__}"
            return
        self.pub.publish(out)
        if self.extra_pub is not None:
            self.extra_pub.publish(out)
        self.published += 1
        self.last_reason = "published"

    def convert(self, msg: VehicleOdometry) -> Odometry:
        position = [float(v) for v in msg.position]
        velocity = [float(v) for v in msg.velocity]
        angular_velocity = [float(v) for v in msg.angular_velocity]
        q_px4 = q_normalize(tuple(float(v) for v in msg.q))  # type: ignore[arg-type]
        if not finite(position + velocity + angular_velocity + list(q_px4)):
            raise ValueError("nonfinite_vehicle_odometry")

        q_ros = ned_frd_to_enu_flu_quat(q_px4)
        out = Odometry()
        now = self.get_clock().now().to_msg()
        out.header.stamp = now
        out.header.frame_id = self.args.frame_id
        out.child_frame_id = self.args.child_frame_id
        ros_position = [position[1], position[0], -position[2]]
        if self.args.zero_initial_position == "YES":
            if self.origin is None:
                self.origin = list(ros_position)
            ros_position = [ros_position[i] - self.origin[i] for i in range(3)]
        out.pose.pose.position.x = ros_position[0]
        out.pose.pose.position.y = ros_position[1]
        out.pose.pose.position.z = ros_position[2]
        out.pose.pose.orientation.w = q_ros[0]
        out.pose.pose.orientation.x = q_ros[1]
        out.pose.pose.orientation.y = q_ros[2]
        out.pose.pose.orientation.z = q_ros[3]
        out.twist.twist.linear.x = velocity[1]
        out.twist.twist.linear.y = velocity[0]
        out.twist.twist.linear.z = -velocity[2]
        out.twist.twist.angular.x = angular_velocity[0]
        out.twist.twist.angular.y = -angular_velocity[1]
        out.twist.twist.angular.z = -angular_velocity[2]
        return out

    def write_summary(self) -> None:
        payload = {
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "input_topic": self.args.input_topic,
            "output_topic": self.args.output_topic,
            "extra_output_topic": self.args.extra_output_topic,
            "frame_id": self.args.frame_id,
            "child_frame_id": self.args.child_frame_id,
            "zero_initial_position": self.args.zero_initial_position == "YES",
            "origin": self.origin,
            "duration_wall_s": time.monotonic() - self.start_wall,
            "received": self.received,
            "published": self.published,
            "dropped": self.dropped,
            "last_reason": self.last_reason,
            "conversion": "PX4 VehicleOdometry NED/FRD -> ROS Odometry ENU/FLU",
            "arm_commands_published": 0,
            "setpoints_published": 0,
        }
        self.summary_path.parent.mkdir(parents=True, exist_ok=True)
        self.summary_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input-topic", default="/fmu/out/vehicle_odometry")
    parser.add_argument("--output-topic", default="/ego/fused_odom")
    parser.add_argument("--extra-output-topic", default="")
    parser.add_argument("--frame-id", default="map")
    parser.add_argument("--child-frame-id", default="base_link")
    parser.add_argument("--zero-initial-position", choices=["NO", "YES"], default="NO")
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--summary", required=True)
    args = parser.parse_args()

    rclpy.init()
    node = Bridge(args)
    start = time.monotonic()
    try:
        while rclpy.ok() and (args.duration <= 0.0 or time.monotonic() - start < args.duration):
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.write_summary()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if node.published > 0 else 2


if __name__ == "__main__":
    raise SystemExit(main())
