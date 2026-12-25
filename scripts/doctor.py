"""Check the active interpreter and SITL prerequisites without changing them."""

import importlib
import os
import platform
import shutil
import subprocess
import sys


def main():
    print(platform.platform(), sys.version, sys.executable)
    missing = []
    for name in [
        "numpy",
        "cv2.aruco",
        "rclpy",
        "px4_msgs.msg",
        "sensor_msgs.msg",
        "rosgraph_msgs.msg",
        "gz.transport13",
        "gz.msgs10.pose_v_pb2",
    ]:
        try:
            root = importlib.import_module(name.split(".")[0])
            if name == "cv2.aruco":
                if not hasattr(root, "aruco"):
                    raise ImportError("Missing OpenCV ArUco support")
            else:
                importlib.import_module(name)
            print(
                name,
                getattr(
                    root, "__version__", getattr(root, "__file__", None) or "available"
                ),
            )
        except (ImportError, OSError) as exc:
            print(name, exc)
            missing.append(name)
    for name in ("ros2", "colcon", "gz", "MicroXRCEAgent", "git", "cmake"):
        print(name, shutil.which(name))
        if not shutil.which(name):
            missing.append(name)
    if os.getenv("ROS_DISTRO") != "jazzy":
        missing.append("source Jazzy")
    if platform.system() != "Linux":
        missing.append("Ubuntu 24.04")
    if shutil.which("gz"):
        probe = subprocess.run(
            ["gz", "sim", "--versions"], text=True, capture_output=True
        )
        versions = probe.stdout.strip()
        print("gz sim", versions)
        if probe.returncode or not versions.startswith("8."):
            print(probe.stderr, "Source scripts/harmonic.sh after the ROS overlay.")
            missing.append("Harmonic")
    if missing:
        print("SITL prerequisites missing:", ", ".join(missing))
    return int(bool(missing))


if __name__ == "__main__":
    sys.exit(main())
