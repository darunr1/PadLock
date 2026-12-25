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
            mod = importlib.import_module(name)
            print(
                name,
                getattr(sys.modules[name.split(".")[0]], "__version__", mod.__file__),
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
        versions = subprocess.check_output(
            ["gz", "sim", "--versions"], text=True
        ).strip()
        print("gz sim", versions)
        if not versions.startswith("8."):
            missing.append("Harmonic")
    if missing:
        print("SITL prerequisites missing:", ", ".join(missing))
    return int(bool(missing))


if __name__ == "__main__":
    sys.exit(main())
