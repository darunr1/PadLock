"""Fresh Linux SITL instance per attempt, with isolated logs and process groups."""

import argparse
from contextlib import contextmanager
from dataclasses import asdict
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

from padlock.offline import SCENARIOS
from padlock.mission import Config
from padlock.benchmark import recorded, score, read

ROOT = Path(__file__).resolve().parents[1]
PX4 = Path(os.environ.get("PX4_DIR", Path.home() / "PX4-Autopilot")).resolve()
BUILD = PX4 / "build/px4_sitl_default"
MODEL = "gz_x500_mono_cam_down"


def output(*args):
    return subprocess.check_output(args, text=True, cwd=ROOT).strip()


@contextmanager
def processes(directory):
    procs = []

    def start(name, *args):
        with (directory / (name + ".log")).open("x") as log:
            p = subprocess.Popen(
                args,
                cwd=ROOT,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        procs.append(p)
        return p

    try:
        yield start
    finally:
        for sig, delay in (
            (signal.SIGINT, 3),
            (signal.SIGTERM, 2),
            (signal.SIGKILL, 0.2),
        ):
            active = False
            for p in reversed(procs):
                p.poll()
                try:
                    os.killpg(p.pid, sig)
                    active = True
                except ProcessLookupError:
                    pass
            if not active:
                break
            time.sleep(delay)
        for p in procs:
            p.wait(timeout=5)


def interrupt_agent(directory, agent, mission):
    """Cut the real DDS link after acquisition. Leave the GCS and PX4 running."""
    ticks = directory / "ticks.csv"
    deadline = time.monotonic() + 180
    while mission.poll() is None and time.monotonic() < deadline:
        rows = read(ticks) if ticks.exists() else []
        if rows and rows[-1]["phase"] == "ALIGN" and rows[-1]["armed"] == "1":
            break
        time.sleep(0.025)
    else:
        raise RuntimeError("Telemetry fault never reached ALIGN")
    if agent.poll() is not None:
        raise RuntimeError("Agent exited before scheduled interruption")
    event = {"cut_after_tick_s": rows[-1]["time_s"], "agent_pid": agent.pid}
    agent.terminate()
    agent.wait(timeout=5)
    mission.wait(timeout=12)
    outcome = json.loads((directory / "outcome.json").read_text())
    last = read(ticks)[-1]
    # The interrupted DDS link cannot report eventual touchdown. Retain
    # independent PX4 console and GCS logs through the automatic response.
    deadline = time.monotonic() + 50
    while time.monotonic() < deadline:
        if (
            "disarmed by landing"
            in (directory / "px4.log").read_text(errors="replace").lower()
        ):
            break
        time.sleep(0.5)
    log = (directory / "px4.log").read_text(errors="replace").lower()
    event.update(
        abort_s=last["time_s"],
        reason=outcome["reason"],
        heartbeat_stopped=last["heartbeat"] == "0",
        px4_disarmed_by_landing="disarmed by landing" in log,
    )
    event["passed"] = (
        outcome["outcome"] == "ABORT"
        and event["reason"] == "telemetry or readiness lost"
        and event["heartbeat_stopped"]
        and event["px4_disarmed_by_landing"]
    )
    (directory / "telemetry.json").write_text(json.dumps(event, indent=2))
    print(event, flush=True)
    if not event["passed"]:
        raise RuntimeError("Telemetry-loss behavior not confirmed")


def configure_gazebo(work, models, software):
    """Build a per-attempt overlay. Never edit upstream models or PX4 files."""
    env = work / "gz_env.sh"
    shutil.copyfile(BUILD / "rootfs/gz_env.sh", env)
    if not software:
        return models
    # Software rasterization shares cores with PX4 and ROS on the hosted VM.
    # Keep the stock optics and mount, and read the resulting CameraInfo.
    camera = ET.parse(models / "mono_cam/model.sdf")
    for field, value in [
        ("camera/image/width", "640"),
        ("camera/image/height", "480"),
        ("update_rate", "20"),
    ]:
        camera.find(".//sensor/" + field).text = value
    (work / "mono_cam").mkdir()
    shutil.copyfile(models / "mono_cam/model.config", work / "mono_cam/model.config")
    camera.write(work / "mono_cam/model.sdf")
    world = ET.parse(models.parent / "worlds/default.sdf")
    world.find(".//physics/real_time_factor").text = "0.6"
    world.write(work / "default.sdf")
    config = ET.parse(PX4 / "src/modules/simulation/gz_bridge/server.config")
    plugins = config.find("plugins")
    for plugin in list(plugins):
        if plugin.get("name") in (
            "custom::GstCameraSystem",
            "custom::OpticalFlowSystem",
        ):
            plugins.remove(plugin)
    config.write(work / "server.config")
    with env.open("a") as f:
        f.write('\nexport GZ_SIM_RESOURCE_PATH="$(pwd):$GZ_SIM_RESOURCE_PATH"\n')
        f.write('export GZ_SIM_SERVER_CONFIG_PATH="$(pwd)/server.config"\n')
        f.write('export PX4_GZ_WORLDS="$(pwd)"\n')
    return work


def attempt(directory, case, gain, calibrate, fault):
    directory.mkdir()
    ns = "padlock_" + str(time.time_ns() % 100000000)
    os.environ.update(
        ROS_DOMAIN_ID="42",
        ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
        PX4_UXRCE_DDS_NS=ns,
        PX4_UXRCE_DDS_PORT="18888",
        PX4_PARAM_UXRCE_DDS_SYNCT="0",
        GZ_PARTITION=ns,
        GZ_IP="127.0.0.1",
        PX4_SIM_MODEL=MODEL,
        PX4_GZ_WORLD="default",
        PX4_PARAM_COM_RC_IN_MODE="4",
        PX4_PARAM_COM_OF_LOSS_T="1.0",
        PX4_PARAM_COM_OBL_RC_ACT="4",
    )
    meta = dict(
        kind="calibration" if calibrate else "sitl",
        utc=datetime.now(timezone.utc).isoformat(),
        case=asdict(case),
        config=asdict(Config(gain=gain)),
        seed=None,
        namespace=ns,
        fault=fault,
        software_rendering=os.getenv("LIBGL_ALWAYS_SOFTWARE") == "1",
        gazebo=output("gz", "sim", "--versions"),
        models=output("git", "-C", PX4 / "Tools/simulation/gz", "rev-parse", "HEAD"),
        messages=output(
            "git", "-C", ROOT / "ros2_ws/src/px4_msgs", "rev-parse", "HEAD"
        ),
        agent=output(
            "git",
            "-C",
            Path(os.getenv("AGENT_DIR", Path.home() / "Micro-XRCE-DDS-Agent")),
            "rev-parse",
            "HEAD",
        ),
        px4=output("git", "-C", PX4, "rev-parse", "HEAD"),
        revision=output("git", "rev-parse", "HEAD"),
    )
    (directory / "attempt.json").write_text(json.dumps(meta, indent=2))
    work = directory / "rootfs"
    work.mkdir()
    models = configure_gazebo(
        work, PX4 / "Tools/simulation/gz/models", meta["software_rendering"]
    )
    with processes(directory) as start:
        if not calibrate:
            # Local ground station and tlog, with PX4 preflight checks intact.
            gcs = start(
                "gcs",
                os.environ.get(
                    "MAVPROXY", str(Path.home() / "padlock-gcs/bin/mavproxy.py")
                ),
                "--master=udpin:127.0.0.1:14550",
                "--daemon",
                "--streamrate=-1",
                "--default-modules=log",
                "--logfile=" + str(directory / "gcs.tlog"),
            )
        agent = start("agent", "MicroXRCEAgent", "udp4", "-p", "18888")
        px = start("px4", BUILD / "bin/px4", "-d", "-w", work, BUILD / "etc")
        os.environ["PADLOCK_PX4_PID"] = str(px.pid)
        end = time.monotonic() + 90
        while time.monotonic() < end:
            if px.poll() is not None or agent.poll() is not None:
                raise RuntimeError("PX4 or DDS agent exited")
            topics = output("gz", "topic", "-l")
            if "x500_mono_cam_down_0/" in topics and "/world/default/clock" in topics:
                (directory / "topics.txt").write_text(topics)
                break
            time.sleep(1)
        else:
            raise RuntimeError("world/model timeout")
        start("camera", "ros2", "launch", "padlock", "camera.launch.py")
        start(
            "clock",
            "ros2",
            "run",
            "ros_gz_bridge",
            "parameter_bridge",
            "/world/default/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "--ros-args",
            "-r",
            "/world/default/clock:=/clock",
        )
        east, north = (8, 8) if calibrate else (-case.start_e, -case.start_n)
        spawn = start(
            "spawn",
            "bash",
            "scripts/spawn_pad.sh",
            "--east",
            str(east),
            "--north",
            str(north),
        )
        if spawn.wait(timeout=45):
            raise RuntimeError("spawn failed")
        if start("streams", "ros2", "run", "padlock", "check_streams").wait(timeout=75):
            raise RuntimeError("stream check failed")
        if calibrate:
            proc = start(
                "fixture",
                sys.executable,
                "simulation/calibrate.py",
                models,
                directory,
            )
            if proc.wait(timeout=70):
                raise RuntimeError("stationary calibration failed")
            return
        if gcs.poll() is not None:
            raise RuntimeError("MAVProxy exited before preflight. Inspect gcs.log")
        truth = directory / "truth.csv"
        logger = start("truth", sys.executable, "simulation/truth.py", truth)
        for _ in range(100):
            if truth.exists() and truth.stat().st_size > 100:
                break
            if logger.poll() is not None:
                raise RuntimeError("truth sink exited")
            time.sleep(0.1)
        else:
            raise RuntimeError("missing Gazebo evaluation poses")
        mission = start(
            "mission",
            "ros2",
            "run",
            "padlock",
            "sitl",
            case.name,
            directory,
            "--gain",
            str(gain),
            "--fault",
            "missing" if fault == "telemetry" else fault,
        )
        if fault == "telemetry":
            return interrupt_agent(directory, agent, mission)
        if mission.wait(timeout=260):
            raise RuntimeError("mission exited without landing confirmation")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "case", choices=["calibrate", "suite"] + [s.name for s in SCENARIOS]
    )
    parser.add_argument("--baseline", action="store_true")
    parser.add_argument(
        "--batch",
        type=int,
        choices=(1, 2, 3),
        help="Run one contiguous five-case batch of the suite on a separate host",
    )
    parser.add_argument(
        "--fault",
        choices=["missing", "stale", "wrong", "invalid", "telemetry"],
        default="missing",
    )
    parser.add_argument("--headless", action="store_true")
    parser.add_argument(
        "--record",
        action="store_true",
        help="Save time-stamped onboard views for a single trial",
    )
    args = parser.parse_args()
    if args.batch and args.case != "suite":
        parser.error("--batch requires suite")
    if args.fault == "telemetry" and args.case != "nominal_08":
        parser.error("Use nominal_08 for the dedicated telemetry-loss diagnostic")
    if args.fault not in ("missing", "telemetry") and args.case not in [
        s.name for s in SCENARIOS if s.loss_phase
    ]:
        parser.error("Use a single interruption scenario for additional fault types")
    if sys.platform != "linux":
        parser.error("Requires Ubuntu 24.04. Run scripts/doctor.py")
    if args.record:
        if args.case in ("suite", "calibrate"):
            parser.error("Record a single trial to avoid affecting benchmark timing")
        os.environ["PADLOCK_RECORD"] = "1"
    if any(
        os.getenv(k)
        for k in (
            "PX4_GZ_MODEL_NAME",
            "PX4_GZ_MODEL_POSE",
            "PX4_GZ_STANDALONE",
            "PX4_SIM_SPEED_FACTOR",
        )
    ):
        parser.error("Use a clean PX4 environment")
    if args.headless:
        os.environ["HEADLESS"] = "1"
    subprocess.run([sys.executable, ROOT / "scripts/doctor.py"], check=True)
    if (
        output("git", "-C", PX4, "rev-parse", "HEAD")
        != "6ea3539157ca358c70a515878b77077af7d4611d"
    ):
        parser.error("Expected pinned PX4 revision")
    directory = (
        ROOT / "results/sitl" / datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    )
    directory.mkdir(parents=True)
    print(directory, flush=True)
    (directory / "packages.txt").write_text(output("dpkg-query", "-W"))
    (directory / "changes.txt").write_text(output("git", "status", "--short"))
    cases = (
        SCENARIOS
        if args.case == "suite"
        else [next((c for c in SCENARIOS if c.name == args.case), SCENARIOS[0])]
    )
    failed = False
    gain = 0.6 if args.baseline else 1.2
    if args.case == "suite":
        (directory / "suite.json").write_text(
            json.dumps([asdict(c) for c in cases], indent=2)
        )
        if args.batch:
            cases = cases[(args.batch - 1) * 5 : args.batch * 5]
            (directory / "batch.txt").write_text(str(args.batch))
    for case in cases:
        trial = directory / case.name
        print(trial, flush=True)
        try:
            attempt(
                trial,
                case,
                gain,
                args.case == "calibrate",
                args.fault,
            )
        except (OSError, subprocess.SubprocessError, RuntimeError) as exc:
            print(exc, file=sys.stderr)
            (trial / "failure.txt").write_text(str(exc))
            failed = True
        if args.case != "calibrate" and args.fault != "telemetry":
            ticks, outcome = recorded(directory, case, gain, args.fault)
            row = score(
                case, ticks, outcome, "baseline" if args.baseline else "feedback", True
            )
            if args.fault in ("stale", "wrong", "invalid"):
                corrupted = [r for r in ticks if r["dropout"] == "1" and r["stamp_s"]]
                row["corrupted_observations"] = len(corrupted)
                row["passed"] &= bool(corrupted) and all(
                    r["valid"] == "0" for r in corrupted
                )
            print(row, flush=True)
            (trial / "assessment.json").write_text(json.dumps(row, indent=2))
            failed |= not row["passed"]
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
