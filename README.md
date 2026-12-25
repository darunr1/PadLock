# PadLock

PadLock explores how a simulated quadrotor can align over an AprilTag landing pad and pause descent when the camera loses sight of it. The current milestone is simulation only. ESP32 hardware and physical flight remain future work.

## What works

* **Offline on Windows** — A synthetic downward camera renders AprilTag 36h11 ID 0. OpenCV estimates relative translation from the pixels. The mission supervisor uses timestamped observations to request bounded velocities, wait for alignment, recover after a dropout or abort. The offline simulator records each tick to CSV.
* **Prepared for Linux** — The ROS 2 package includes a one-way Gazebo camera bridge and a read-only PX4 telemetry check. Neither has been run against live SITL yet. There is no vehicle command publisher, arming logic or live landing controller.

## Run the offline checks

On the development PC, run this from the repository root in PowerShell. It uses the isolated Python environment in `%LOCALAPPDATA%\PadLock\venv`.

```powershell
.\scripts\offline.cmd
```

For a new Windows checkout with Python 3.12 installed, use these commands.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements-dev.txt
.\scripts\offline.cmd .\.venv\Scripts\python.exe
```

On Linux, run the offline suite in a separate Python 3.12 environment.

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-dev.txt
python -m pytest -q
PYTHONPATH=ros2_ws/src/padlock python -m padlock.offline
```

Open `results/offline/summary.csv` for the outcome of every scenario. A separate CSV per run records time, phase, visual offsets, requested NED velocities, dropout flags and evaluation truth. Rerunning replaces the corresponding logs. Pass `--output results/another-run` to `python -m padlock.offline` to preserve a run.

### Interpreting the regression

[Scenarios and dynamics](ros2_ws/src/padlock/padlock/offline.py) use ten fixed starting offsets in metres and five timed camera interruptions. The loop runs at 20 Hz. The synthetic camera is 640 × 480 with a 320 px focal length, zero yaw and no tilt. Only the renderer and evaluator know the true pad-relative horizontal position.

The [supervisor](ros2_ws/src/padlock/padlock/mission.py) requires 0.5 s within 8 cm before descent. An absent, wrong, invalid or stale observation stops guided descent. Recovery times out at 2 s. The normal terminal handoff begins at 0.55 m, where the offline simulator takes over the remaining vertical motion. The controller must receive touchdown confirmation to complete.

* A nominal pass requires touchdown within 0.25 m. All ten nominal cases remain in the denominator.
* A dropout pass requires entering recovery and requesting no descent during the interruption. Four cases must reacquire and land. The three-second interruption must abort, so `success=False` and `passed=True` are expected together for that case. Its error is the last available error, measured before touchdown.

These runs assume perfect velocity tracking, a level camera, ideal images and a mock landing procedure. They exercise the software logic. Their errors cannot estimate PX4 or physical aircraft performance.

## Start the ROS 2 and PX4 integration

Follow [the Linux setup and smoke test](docs/sitl.md) to launch the stock downward-camera X500, spawn the pad and check all four streams. The proposed baseline is Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, PX4 v1.16.0 and Micro XRCE-DDS Agent v2.4.3. See the guide for source revisions and validation status.

The next milestone is to verify the streams, camera orientation and intrinsics in Gazebo, then check measured tag pose at known stationary offsets. Offboard control, PX4 landing confirmation and the 15 SITL trials remain open.
