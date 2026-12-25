"""Read-only SITL smoke test. Never publishes vehicle commands."""

from math import isfinite
import os
from time import monotonic

import rclpy
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from .streams import StreamCheck, valid_image, valid_position


def stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def main():
    rclpy.init()
    node = rclpy.create_node("padlock_check_streams")
    check = StreamCheck()
    dimensions = {}

    def status(msg):
        check.observe("status", msg.timestamp, not msg.failsafe, monotonic())

    def position(msg):
        check.observe("position", msg.timestamp, valid_position(msg), monotonic())

    def image(msg):
        dimensions["image"] = (msg.width, msg.height)
        check.observe("image", stamp_ns(msg), valid_image(msg), monotonic())

    def info(msg):
        dimensions["intrinsics"] = (msg.width, msg.height)
        valid = all(isfinite(f) and f > 0 for f in (msg.k[0], msg.k[4]))
        check.observe("intrinsics", stamp_ns(msg), valid, monotonic())

    prefix = os.getenv("PX4_UXRCE_DDS_NS", "").strip("/")
    base = ("/" + prefix if prefix else "") + "/fmu/out/"
    for message, topic, callback in (
        (VehicleStatus, base + "vehicle_status_v1", status),
        (VehicleLocalPosition, base + "vehicle_local_position", position),
        (Image, "/padlock/image", image),
        (CameraInfo, "/padlock/camera_info", info),
    ):
        node.create_subscription(message, topic, callback, qos_profile_sensor_data)
    try:
        deadline = monotonic() + 60.0
        while rclpy.ok() and monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if (
                not check.missing(monotonic())
                and dimensions["image"] == dimensions["intrinsics"]
            ):
                node.get_logger().info(
                    f"PX4 and camera streams ready {dimensions['image']}"
                )
                return 0
        node.get_logger().error(
            f"Missing, stale or invalid streams {check.missing(monotonic())}, sizes {dimensions}"
        )
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
