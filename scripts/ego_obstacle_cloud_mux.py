#!/usr/bin/env python3
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header


def xyz(point):
    try:
        return float(point["x"]), float(point["y"]), float(point["z"])
    except Exception:
        return float(point[0]), float(point[1]), float(point[2])


def finite3(x, y, z):
    return math.isfinite(x) and math.isfinite(y) and math.isfinite(z)


def voxel(points, leaf, max_points):
    if leaf <= 0:
        return points[:max_points]
    kept = {}
    inv = 1.0 / leaf
    for p in points:
        key = (int(math.floor(p[0] * inv)), int(math.floor(p[1] * inv)), int(math.floor(p[2] * inv)))
        if key not in kept:
            kept[key] = p
            if len(kept) >= max_points:
                break
    return list(kept.values())


class ObstacleCloudMux(Node):
    def __init__(self, args):
        super().__init__("ego_obstacle_cloud_mux")
        self.args = args
        self.last_lidar = []
        self.last_camera = []
        self.lidar_in = 0
        self.camera_in = 0
        self.lidar_out = 0
        self.camera_out = 0
        self.merged_out = 0
        self.start_wall = time.monotonic()
        self.summary_path = Path(args.summary)

        self.create_subscription(PointCloud2, args.lidar_topic, self.on_lidar, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, args.camera_topic, self.on_camera, qos_profile_sensor_data)
        pub_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.lidar_pub = self.create_publisher(PointCloud2, args.lidar_filtered_topic, pub_qos)
        self.camera_pub = self.create_publisher(PointCloud2, args.camera_filtered_topic, pub_qos)
        self.merged_pub = self.create_publisher(PointCloud2, args.merged_topic, pub_qos)
        self.ego_pub = self.create_publisher(PointCloud2, args.ego_merged_topic, pub_qos)
        self.timer = self.create_timer(0.2, self.publish_merged)
        self.summary_timer = self.create_timer(1.0, self.write_summary)

    def make_cloud(self, points):
        header = Header()
        header.stamp = self.get_clock().now().to_msg()
        header.frame_id = self.args.output_frame
        return point_cloud2.create_cloud_xyz32(header, points)

    def on_lidar(self, msg):
        self.lidar_in += 1
        points = []
        for point in point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
            x, y, z = xyz(point)
            if not finite3(x, y, z):
                continue
            r = math.sqrt(x * x + y * y + z * z)
            if r < self.args.lidar_min_range or r > self.args.lidar_max_range:
                continue
            if self.args.lidar_min_z <= z <= self.args.lidar_max_z:
                points.append((x, y, z))
        self.last_lidar = voxel(points, self.args.lidar_voxel, self.args.lidar_max_points)
        self.lidar_out = len(self.last_lidar)
        self.lidar_pub.publish(self.make_cloud(self.last_lidar))

    def on_camera(self, msg):
        self.camera_in += 1
        points = []
        for point in point_cloud2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
            xo, yo, zo = xyz(point)
            if not finite3(xo, yo, zo):
                continue
            if zo < self.args.camera_min_depth or zo > self.args.camera_max_depth:
                continue
            x = zo + self.args.camera_tx
            y = -xo + self.args.camera_ty
            z = -yo + self.args.camera_tz
            if not (self.args.camera_min_x <= x <= self.args.camera_max_x):
                continue
            if not (self.args.camera_min_y <= y <= self.args.camera_max_y):
                continue
            if not (self.args.camera_min_z <= z <= self.args.camera_max_z):
                continue
            points.append((x, y, z))
        self.last_camera = voxel(points, self.args.camera_voxel, self.args.camera_max_points)
        self.camera_out = len(self.last_camera)
        self.camera_pub.publish(self.make_cloud(self.last_camera))

    def publish_merged(self):
        merged = self.last_lidar + self.last_camera
        if not merged:
            return
        cloud = self.make_cloud(merged[: self.args.merged_max_points])
        self.merged_pub.publish(cloud)
        self.ego_pub.publish(cloud)
        self.merged_out = len(merged[: self.args.merged_max_points])

    def write_summary(self):
        payload = {
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "lidar_topic": self.args.lidar_topic,
            "camera_topic": self.args.camera_topic,
            "output_frame": self.args.output_frame,
            "lidar_filtered_topic": self.args.lidar_filtered_topic,
            "camera_filtered_topic": self.args.camera_filtered_topic,
            "merged_topic": self.args.merged_topic,
            "ego_merged_topic": self.args.ego_merged_topic,
            "duration_wall_s": time.monotonic() - self.start_wall,
            "lidar_messages": self.lidar_in,
            "camera_messages": self.camera_in,
            "last_lidar_points": self.lidar_out,
            "last_camera_points": self.camera_out,
            "last_merged_points": self.merged_out,
            "filters": {
                "lidar": {
                    "range_m": [self.args.lidar_min_range, self.args.lidar_max_range],
                    "z_m": [self.args.lidar_min_z, self.args.lidar_max_z],
                    "voxel_m": self.args.lidar_voxel,
                    "max_points": self.args.lidar_max_points,
                },
                "camera": {
                    "extrinsic": "D455 optical axes converted to body axes, then translated into output frame",
                    "translation_m": [self.args.camera_tx, self.args.camera_ty, self.args.camera_tz],
                    "depth_m": [self.args.camera_min_depth, self.args.camera_max_depth],
                    "x_m": [self.args.camera_min_x, self.args.camera_max_x],
                    "y_m": [self.args.camera_min_y, self.args.camera_max_y],
                    "z_m": [self.args.camera_min_z, self.args.camera_max_z],
                    "voxel_m": self.args.camera_voxel,
                    "max_points": self.args.camera_max_points,
                },
            },
        }
        self.summary_path.parent.mkdir(parents=True, exist_ok=True)
        self.summary_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--lidar-topic", default="/cloud_registered")
    parser.add_argument("--camera-topic", default="/camera/d455_forward_down/depth/color/points")
    parser.add_argument("--output-frame", default="camera_init")
    parser.add_argument("--lidar-filtered-topic", default="/perception/mid360_filtered_cloud")
    parser.add_argument("--camera-filtered-topic", default="/perception/d455_filtered_cloud")
    parser.add_argument("--merged-topic", default="/perception/obstacles_cloud")
    parser.add_argument("--ego-merged-topic", default="drone_0_perception_obstacles_cloud")
    parser.add_argument("--summary", required=True)
    parser.add_argument("--lidar-min-range", type=float, default=0.25)
    parser.add_argument("--lidar-max-range", type=float, default=15.0)
    parser.add_argument("--lidar-min-z", type=float, default=-2.0)
    parser.add_argument("--lidar-max-z", type=float, default=3.0)
    parser.add_argument("--lidar-voxel", type=float, default=0.10)
    parser.add_argument("--lidar-max-points", type=int, default=12000)
    parser.add_argument("--camera-min-depth", type=float, default=0.25)
    parser.add_argument("--camera-max-depth", type=float, default=5.0)
    parser.add_argument("--camera-tx", type=float, default=0.0)
    parser.add_argument("--camera-ty", type=float, default=0.0)
    parser.add_argument("--camera-tz", type=float, default=0.0)
    parser.add_argument("--camera-min-x", type=float, default=0.25)
    parser.add_argument("--camera-max-x", type=float, default=5.0)
    parser.add_argument("--camera-min-y", type=float, default=-3.0)
    parser.add_argument("--camera-max-y", type=float, default=3.0)
    parser.add_argument("--camera-min-z", type=float, default=-1.5)
    parser.add_argument("--camera-max-z", type=float, default=2.0)
    parser.add_argument("--camera-voxel", type=float, default=0.15)
    parser.add_argument("--camera-max-points", type=int, default=8000)
    parser.add_argument("--merged-max-points", type=int, default=20000)
    args = parser.parse_args()

    rclpy.init()
    node = ObstacleCloudMux(args)
    try:
        rclpy.spin(node)
    finally:
        node.write_summary()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
