"""Independent Gazebo evaluation sink. The controller never reads this file."""

import csv
from pathlib import Path
import sys
import time
from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V


def main():
    node = Node()
    topic = "/world/default/dynamic_pose/info"
    with Path(sys.argv[1]).open("x", newline="", buffering=1) as f:
        writer = csv.writer(f)
        writer.writerow(["sim_s", "north_m", "east_m", "up_m"])

        def record(msg):
            t = msg.header.stamp
            for pose in msg.pose:
                if pose.name == "x500_mono_cam_down_0":
                    p = pose.position
                    writer.writerow([t.sec + t.nsec * 1e-9, p.y, p.x, p.z])

        if not node.subscribe(Pose_V, topic, record):
            raise RuntimeError(topic)
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            node.unsubscribe(topic)


if __name__ == "__main__":
    main()
