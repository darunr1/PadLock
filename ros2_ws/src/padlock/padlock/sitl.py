"""ROS 2 adapter for a locally launched and isolated Gazebo SITL instance."""

import argparse
import csv
from contextlib import ExitStack
import json
import os
from math import hypot, nan
from pathlib import Path
from time import monotonic

import cv2
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
    VehicleAttitude,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)
from .check_streams import stamp_ns
from .flight import Flight, GroundCheck, State, inject
from .mission import Config, Mission, Phase
from .offline import SCENARIOS
from .perception import Intrinsics, estimate, rotation
from .streams import valid_position

COMMANDS = {
    "mode": (VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0),
    "arm": (VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0),
    "land": (VehicleCommand.VEHICLE_CMD_NAV_LAND, 0.0, 0.0),
}
GUIDED = {Phase.ACQUIRE, Phase.ALIGN, Phase.DESCEND, Phase.RECOVER}


def namespace():
    env = os.environ
    ns = env.get("PX4_UXRCE_DDS_NS", "")
    pid = env.get("PADLOCK_PX4_PID", "")
    exe = Path("/proc") / pid / "exe"
    if not (
        pid.isdigit()
        and ns.startswith("padlock_")
        and ns[8:].isdigit()
        and env.get("ROS_DOMAIN_ID") == "42"
        and env.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST"
        and env.get("GZ_PARTITION") == ns
        and exe.is_file()
        and str(exe.resolve()).endswith("/build/px4_sitl_default/bin/px4")
        and ("PX4_UXRCE_DDS_NS=" + ns).encode()
        in (exe.parent / "environ").read_bytes().split(b"\0")
    ):
        raise RuntimeError("Run scripts/sitl.py with a local isolated PX4 SITL process")
    return "/" + ns + "/fmu/"


def setpoint(cmd, us):
    unused = [nan] * 3
    return TrajectorySetpoint(
        timestamp=us,
        velocity=[float(cmd.north), float(cmd.east), float(cmd.down)],
        position=unused,
        acceleration=unused,
        jerk=unused,
        yaw=nan,
        yawspeed=nan,
    )


def request(name, us):
    code, a, b = COMMANDS[name]
    return VehicleCommand(
        timestamp=us,
        command=code,
        param1=a,
        param2=b,
        target_system=1,
        target_component=1,
        source_system=1,
        source_component=191,
        from_external=True,
    )


class Adapter:
    def __init__(self, node, base):
        self.node = node
        self.data = {}
        self.bad = set()
        self.duplicates = set()
        self.ground = GroundCheck()
        self.ack = ""
        self.frames = []
        self.cached = (None, None)
        self.sim = 0.0
        self.clock_wall = 0.0
        self.broken = False
        self.last_image = 0
        self.deadlines = {
            "vehicle_status_v1": 1.5,
            "vehicle_land_detected": 2.5,
            "vehicle_attitude": 0.30,
            "vehicle_local_position": 0.4,
        }
        for name, cls in zip(
            self.deadlines,
            (VehicleStatus, VehicleLandDetected, VehicleAttitude, VehicleLocalPosition),
        ):
            node.create_subscription(
                cls,
                base + "out/" + name,
                lambda m, k=name: self.save(k, m, m.timestamp),
                qos_profile_sensor_data,
            )
        node.create_subscription(
            VehicleCommandAck,
            base + "out/vehicle_command_ack",
            self.on_ack,
            qos_profile_sensor_data,
        )
        node.create_subscription(Clock, "/clock", self.clock, qos_profile_sensor_data)
        node.create_subscription(
            Image, "/padlock/image", self.image, qos_profile_sensor_data
        )
        node.create_subscription(
            CameraInfo,
            "/padlock/camera_info",
            lambda m: self.save("info", m, stamp_ns(m)),
            qos_profile_sensor_data,
        )
        self.mode = node.create_publisher(
            OffboardControlMode, base + "in/offboard_control_mode", 1
        )
        self.sp = node.create_publisher(
            TrajectorySetpoint, base + "in/trajectory_setpoint", 1
        )
        self.cmd = node.create_publisher(VehicleCommand, base + "in/vehicle_command", 1)

    def on_ack(self, m):
        self.ack = f"{m.command}/{m.result}"
        self.node.get_logger().info(f"PX4 command/result {self.ack}")

    def clock(self, m):
        t = m.clock.sec + m.clock.nanosec * 1e-9
        if t < self.sim:
            self.broken = True
        if t > self.sim:
            self.sim, self.clock_wall = t, monotonic()

    def save(self, key, m, stamp):
        previous = self.data.get(key)
        if stamp <= 0 or (previous and stamp < previous[0]):
            if key not in self.bad:
                print(
                    f"Invalid {key} stamp {stamp} after {previous and previous[0]}",
                    flush=True,
                )
            self.bad.add(key)
            return
        if previous and stamp == previous[0]:
            # PX4 may publish twice in one physics step. Keep the latest
            # status (including failsafe) but never extend the receipt deadline
            # or repair a regression without an advancing source timestamp.
            if key not in self.duplicates:
                print(f"Repeated {key} stamp {stamp}", flush=True)
                self.duplicates.add(key)
            if key == "vehicle_status_v1":
                self.data[key] = (stamp, m, previous[2])
            return
        self.bad.discard(key)
        self.data[key] = (stamp, m, monotonic())

    def image(self, m):
        t = stamp_ns(m)
        if t <= self.last_image:
            self.frames.clear()
            return
        self.last_image = t
        self.frames = (self.frames + [m])[-4:]

    def state(self, wall):
        if not self.deadlines.keys() <= self.data.keys():
            return None
        status, land, att, pos = [self.data[k][1] for k in self.deadlines]
        ready = all(
            k not in self.bad and wall - self.data[k][2] <= ttl
            for k, ttl in self.deadlines.items()
        )
        ready &= (
            not status.failsafe
            and status.system_id == 1
            and status.component_id == 1
            and valid_position(pos)
            and pos.v_xy_valid
            and pos.v_z_valid
        )
        try:
            self.down_cos = float(rotation(att.q)[2, 2])
        except ValueError:
            self.down_cos = nan
            ready = False
        self.speed = hypot(pos.vx, pos.vy, pos.vz)
        settled = self.ground.update(
            self.sim,
            ready and land.landed and status.pre_flight_checks_pass,
            self.speed,
            self.down_cos,
        )
        return State(
            ready,
            status.pre_flight_checks_pass,
            status.arming_state == status.ARMING_STATE_ARMED,
            status.nav_state == status.NAVIGATION_STATE_OFFBOARD,
            status.nav_state == status.NAVIGATION_STATE_AUTO_LAND,
            land.landed,
            land.timestamp,
            pos.z,
            pos.z_reset_counter,
            pos.heading_good_for_control,
            settled,
        )

    def observe(self, now):
        frames = [m for m in self.frames if 0 <= now - stamp_ns(m) * 1e-9 <= 0.2]
        if not frames or "info" not in self.data or "info" in self.bad:
            return None
        info_ns, info, wall = self.data["info"]
        image = frames[-1]
        t = stamp_ns(image) * 1e-9
        if monotonic() - wall > 1 or abs(t - info_ns * 1e-9) > 0.25:
            return None
        if self.cached[0] != t:
            try:
                cam = Intrinsics.read(info)
                obs = estimate(
                    cam.gray(image), cam, t, self.data["vehicle_attitude"][1].q
                )
            except (ValueError, cv2.error):
                obs = None
            self.cached = t, obs
        return self.cached[1]

    def send(self, out):
        us = round(self.sim * 1e6)
        if out.heartbeat:
            self.mode.publish(OffboardControlMode(timestamp=us, velocity=True))
            self.sp.publish(setpoint(out.command, us))
        if out.request:
            self.cmd.publish(request(out.request, us))


def run(io, case, flight, file, fault, recording=None):
    start = monotonic()
    report = start + 3
    last = loss = epoch = prev_wall = prev_phase = None
    log = None
    while rclpy.ok() and monotonic() - start < 240:
        rclpy.spin_once(io.node, timeout_sec=0.02)
        now, wall = io.sim, monotonic()
        if io.broken or (last is not None and wall - io.clock_wall > 0.5):
            flight.fail("Gazebo clock lost")
            break
        if last is not None and now - last < 0.049:
            continue
        s = io.state(wall)
        if last is None:
            if wall >= report:
                print(
                    "Startup",
                    s,
                    "sim",
                    now,
                    "received",
                    list(io.data),
                    "invalid",
                    list(io.bad),
                    "speed_mps",
                    getattr(io, "speed", None),
                    "down_cos",
                    getattr(io, "down_cos", None),
                    "frames",
                    len(io.frames),
                    "readers",
                    [p.get_subscription_count() for p in (io.mode, io.cmd, io.sp)],
                    flush=True,
                )
                report = wall + 5
            if wall - start > 60:
                flight.fail("startup timeout")
                break
            if not (
                now
                and s
                and s.ready
                and s.settled
                and io.frames
                and "info" in io.data
                and wall - io.clock_wall < 0.5
            ):
                continue
            if not all(p.get_subscription_count() for p in (io.mode, io.cmd, io.sp)):
                continue
            epoch = now
        m = flight.mission
        if loss is None and m.phase == case.loss_phase and now - m.entered >= 0.25:
            loss = now
        lost = loss is not None and now - loss < case.loss_seconds
        guided = m.phase in GUIDED
        obs = io.observe(now) if guided and s.heading_ready else None
        if lost:
            obs = inject(obs, fault)
        valid = m.valid(obs, now)
        wall = monotonic()
        if wall - io.clock_wall > 0.35 or (
            last is not None and wall - prev_wall > 0.35
        ):
            flight.fail("wall stall")
            break
        out = flight.step(now, s, obs)
        io.send(out)
        cmd = out.command
        row = dict(
            time_s=now - epoch,
            sim_s=now,
            wall_s=wall - start,
            phase=cmd.phase.value,
            dropout=int(lost),
            guided=int(guided),
            valid=int(valid),
            stamp_s=obs.stamp if obs else "",
            tag_id=obs.tag_id if obs else "",
            observed_n_m=obs.north if obs else "",
            observed_e_m=obs.east if obs else "",
            depth_m=obs.depth if obs else "",
            cmd_n_mps=cmd.north,
            cmd_e_mps=cmd.east,
            cmd_d_mps=cmd.down,
            armed=int(s.armed),
            offboard=int(s.offboard),
            auto_land=int(s.auto_land),
            landed=int(s.landed),
            detector_us=s.detector_us,
            confirmed=int(flight.touchdown),
            z_m=s.z_m,
            request=out.request,
            ack=io.ack,
            heartbeat=int(out.heartbeat),
            ready=int(s.ready),
            heading_ready=int(s.heading_ready),
            preflight=int(s.preflight),
            settled=int(s.settled),
            speed_mps=io.speed,
            down_cos=io.down_cos,
        )
        if log is None:
            log = csv.DictWriter(file, fieldnames=row)
            log.writeheader()
        log.writerow(row)
        file.flush()
        if recording:
            recording.capture(io.frames, row)
        io.ack = ""
        if last is None or prev_phase != cmd.phase:
            print(f"{now - epoch:.2f} s {cmd.phase.value}", flush=True)
            if not s.ready:
                print(
                    s,
                    "bad",
                    io.bad,
                    "ages",
                    {k: round(wall - v[2], 3) for k, v in io.data.items()},
                    flush=True,
                )
        last, prev_wall, prev_phase = now, wall, cmd.phase
        if flight.done:
            break
    if not flight.done:
        flight.fail("interrupted or wall timeout")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("case", choices=[c.name for c in SCENARIOS])
    parser.add_argument("directory", type=Path)
    parser.add_argument("--gain", type=float, choices=[0.6, 1.2], default=1.2)
    parser.add_argument(
        "--fault", choices=["missing", "stale", "wrong", "invalid"], default="missing"
    )
    args = parser.parse_args()
    cv2.setNumThreads(1)
    base = namespace()
    case = next(c for c in SCENARIOS if c.name == args.case)
    flight = Flight(Mission(Config(gain=args.gain)))
    rclpy.init()
    node = rclpy.create_node("padlock_sitl")
    try:
        with ExitStack() as stack:
            file = stack.enter_context(
                (args.directory / "ticks.csv").open("x", newline="")
            )
            recording = None
            if os.getenv("PADLOCK_RECORD") == "1":
                from .recording import Recording

                recording = Recording(args.directory)
                stack.callback(recording.close)
            run(Adapter(node, base), case, flight, file, args.fault, recording)
        result = dict(
            outcome=flight.mission.phase.value,
            reason=flight.reason,
            confirmed=flight.touchdown,
            disarmed_confirmation=flight.disarmed_confirmation,
        )
        (args.directory / "outcome.json").write_text(json.dumps(result, indent=2))
        print(result)
        return int(not result["disarmed_confirmation"])
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
