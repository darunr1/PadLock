"""Encode actual camera captures at their simulation timestamps using FFmpeg."""

import csv
import os
from pathlib import Path
import subprocess
import sys


def encode(directory, *, summary=False):
    with (directory / "frames.csv").open() as file:
        rows = list(csv.DictReader(file))
    if len(rows) < 2:
        raise ValueError("Too few camera frames")
    with (directory / "frames/sequence.txt").open("w") as file:
        for i, row in enumerate(rows):
            if row["file"] != f"{i:05d}.jpg":
                raise ValueError("Missing frame")
            print(f"file '{row['file']}'", file=file)
            if i + 1 < len(rows):
                duration = float(rows[i + 1]["image_sim_s"]) - float(row["image_sim_s"])
                if duration <= 0:
                    raise ValueError("Non-advancing frame")
                print(f"duration {duration:.6f}", file=file)
        if summary:
            print(
                "file 'summary.jpg'",
                "duration 3",
                "file 'summary.jpg'",
                sep="\n",
                file=file,
            )
    subprocess.run(
        [
            os.getenv("FFMPEG", "ffmpeg"),
            "-loglevel",
            "error",
            "-n",
            "-f",
            "concat",
            "-i",
            "frames/sequence.txt",
            "-fps_mode",
            "vfr",
            "-c:v",
            "libx264",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            "onboard.mp4",
        ],
        cwd=directory,
        check=True,
    )


if __name__ == "__main__":
    encode(Path(sys.argv[1]))
