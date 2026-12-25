"""Read-only Gazebo fixture. Place the pad at ENU (8,8) before running."""

import argparse
from contextlib import contextmanager
import csv
from copy import deepcopy
from math import hypot, sqrt
from pathlib import Path
import subprocess
from time import monotonic
import xml.etree.ElementTree as ET

import cv2
import rclpy
from rclpy.qos import qos_profile_default
from sensor_msgs.msg import CameraInfo, Image

from padlock.perception import Intrinsics, estimate
from padlock.check_streams import stamp_ns

# Known pad relative to sensor, NED metres. A Gazebo camera facing east
# and pitched down by pi/2 has image top along east.
POSES = [(0.0, 0.0, 2.0), (0.35, -0.50, 3.0), (-0.40, 0.25, 2.5)]


def fixture(models):
    sensor = ET.parse(models / "mono_cam/model.sdf").find(".//sensor")
    sdf = ET.Element("sdf", version="1.9")
    model = ET.SubElement(sdf, "model", name="calibration")
    ET.SubElement(model, "static").text = "true"
    for i, (n, e, d) in enumerate(POSES):
        link = ET.SubElement(model, "link", name=f"camera{i}")
        ET.SubElement(
            link, "pose"
        ).text = f"{8 - e} {8 - n} {d + 0.0025} 0 1.57079632679 0"
        cam = deepcopy(sensor)
        ET.SubElement(cam, "topic").text = f"/fixture{i}/image"
        cam.find("update_rate").text = "5"
        link.append(cam)
    return ET.tostring(sdf, encoding="unicode")


@contextmanager
def bridge():
    args = ["ros2", "run", "ros_gz_bridge", "parameter_bridge"]
    for i in range(len(POSES)):
        args += [
            f"/fixture{i}/image@sensor_msgs/msg/Image[gz.msgs.Image",
            f"/fixture{i}/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
        ]
    proc = subprocess.Popen(args)
    try:
        yield
    finally:
        proc.terminate()
        proc.wait(timeout=10)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("models", type=Path)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    path = args.directory / "fixture.sdf"
    path.write_text(fixture(args.models))
    reply = subprocess.check_output(
        [
            "gz",
            "service",
            "-s",
            "/world/default/create",
            "--reqtype",
            "gz.msgs.EntityFactory",
            "--reptype",
            "gz.msgs.Boolean",
            "--timeout",
            "5000",
            "--req",
            f'sdf_filename: "{path.resolve()}"',
        ],
        text=True,
    )
    if "data: true" not in reply:
        raise RuntimeError(reply)
    rclpy.init()
    node = rclpy.create_node("padlock_calibrate")
    cameras = {}
    samples = [0] * len(POSES)
    stamps = [0] * len(POSES)
    passed = True
    with bridge(), (args.directory / "calibration.csv").open("x", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            "pose stamp_ns expected_n expected_e expected_d north east depth xy_error_m depth_error_m K passed".split()
        )

        def image(msg, i):
            nonlocal passed
            if i not in cameras or samples[i] >= 10 or stamp_ns(msg) <= stamps[i]:
                return
            stamps[i] = stamp_ns(msg)
            cam = cameras[i]
            gray = cam.gray(msg)
            if not samples[i]:
                cv2.imwrite(str(args.directory / f"fixture{i}.png"), gray)
            obs = estimate(gray, cam, stamps[i] * 1e-9, [sqrt(0.5), 0, 0, sqrt(0.5)], 0)
            n, e, d = POSES[i]
            row = [i, stamps[i], n, e, d]
            if obs:
                xy = hypot(obs.north - n, obs.east - e)
                dz = abs(obs.depth - d)
                ok = xy <= 0.05 and dz <= 0.15
                row.extend([obs.north, obs.east, obs.depth, xy, dz])
            else:
                ok = False
                row.extend([""] * 5)
            writer.writerow([*row, cam.k, ok])
            passed &= ok
            samples[i] += 1

        for i in range(len(POSES)):

            def info(msg, i=i):
                cameras[i] = Intrinsics.read(msg)

            # Static metrology needs complete delivery of three simultaneous
            # image streams. Match the bridge's default reliable publisher.
            node.create_subscription(
                CameraInfo, f"/fixture{i}/camera_info", info, qos_profile_default
            )
            node.create_subscription(
                Image,
                f"/fixture{i}/image",
                lambda msg, i=i: image(msg, i),
                qos_profile_default,
            )
        end = monotonic() + 45
        while min(samples) < 10 and monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.try_shutdown()
    print("Calibration frame counts", samples)
    return int(not passed or min(samples) < 10)


if __name__ == "__main__":
    raise SystemExit(main())
