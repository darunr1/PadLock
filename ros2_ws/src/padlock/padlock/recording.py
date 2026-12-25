"""Optional onboard footage for a single non-benchmark SITL run."""

import csv
import cv2
import numpy as np
from .streams import valid_image


class Recording:
    """Save only received frames. Keep raw frame times and controller tick times."""

    def __init__(self, directory):
        self.frames = directory / "frames"
        self.frames.mkdir()
        self.file = (directory / "frames.csv").open("x", newline="", buffering=1)
        self.log = csv.writer(self.file)
        self.log.writerow(["file", "image_sim_s", "tick_sim_s", "phase"])
        self.last = -1.0
        self.index = 0

    def capture(self, frames, row):
        for msg in reversed(frames):
            stamp = msg.header.stamp
            t = stamp.sec + stamp.nanosec * 1e-9
            if (
                t <= self.last
                or not 0 <= row["sim_s"] - t <= 0.2
                or not valid_image(msg)
            ):
                continue
            if t - self.last < 0.09 and not row["confirmed"]:
                return
            data = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
            if msg.encoding == "mono8":
                bgr = cv2.cvtColor(data[:, : msg.width], cv2.COLOR_GRAY2BGR)
            else:
                channels = 4 if "a" in msg.encoding else 3
                bgr = data[:, : msg.width * channels].reshape(
                    msg.height, msg.width, channels
                )[:, :, :3]
                if msg.encoding.startswith("r"):
                    bgr = bgr[:, :, ::-1]
            view = cv2.resize(bgr, (640, 480), interpolation=cv2.INTER_AREA)
            view = cv2.copyMakeBorder(
                view, 0, 80, 0, 0, cv2.BORDER_CONSTANT, value=(48, 30, 17)
            )
            lines = [
                f"PX4 SITL   {row['time_s']:.2f} s   {row['phase']}   observation masked: {row['dropout']}",
                f"Armed: {row['armed']}   AUTO_LAND: {row['auto_land']}   touchdown confirmed: {row['confirmed']}",
            ]
            for y, line in zip((511, 543), lines):
                cv2.putText(
                    view,
                    line,
                    (12, y),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.54,
                    (255, 255, 255),
                    1,
                    cv2.LINE_AA,
                )
            name = f"{self.index:05d}.jpg"
            if not cv2.imwrite(str(self.frames / name), view):
                raise OSError(name)
            self.log.writerow([name, t, row["sim_s"], row["phase"]])
            self.index += 1
            self.last = t
            return

    def close(self):
        self.file.close()
