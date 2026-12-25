"""Check PX4 estimates in the two simulator seconds before the first armed tick.

Optional forensic tool. Requires the original MAVProxy logs and pymavlink.
"""

import argparse
from math import acos, cos, degrees, hypot
from pathlib import Path

from pymavlink import mavutil

from padlock.benchmark import read, table


def inspect(trial):
    ticks = read(trial / "ticks.csv")
    arm = next(float(r["sim_s"]) for r in ticks if r["armed"] == "1")
    velocities, tilts = [], []
    source = mavutil.mavlink_connection(str(trial / "gcs.tlog"))
    try:
        while (
            msg := source.recv_match(type=["ATTITUDE", "LOCAL_POSITION_NED"])
        ) is not None:
            stamp = msg.time_boot_ms * 0.001
            if stamp >= arm:
                continue
            if stamp < arm - 2:
                continue
            if msg.get_type() == "ATTITUDE":
                tilts.append(degrees(acos(cos(msg.roll) * cos(msg.pitch))))
            else:
                velocities.append(hypot(msg.vx, msg.vy, msg.vz))
    finally:
        source.close()
    truth = [r for r in read(trial / "truth.csv") if arm - 2 <= float(r["sim_s"]) < arm]
    return dict(
        scenario=trial.name,
        arm_sim_s=arm,
        velocity_n=len(velocities),
        peak_speed_mps=max(velocities),
        attitude_n=len(tilts),
        peak_tilt_deg=max(tilts),
        truth_n=len(truth),
        max_distance_from_spawn_m=max(
            hypot(float(r["north_m"]), float(r["east_m"])) for r in truth
        ),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("suite", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    table(args.output, [inspect(d) for d in sorted(args.suite.glob("nominal_*"))])
