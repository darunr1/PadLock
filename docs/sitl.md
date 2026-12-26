# Ubuntu setup and SITL runbook

Use only a dedicated simulation environment, disconnected from aircraft and radios. Check [current gate status](../README.md) before interpreting any output. The optional manual smoke test at the end leaves the simulated X500 on the ground.

On Windows, `wsl.exe --list --verbose` must show Ubuntu 24.04 with version 2. If WSL is absent, [Microsoft's installation procedure](https://learn.microsoft.com/en-us/windows/wsl/install) requires an administrator PowerShell session. Run `wsl.exe --install -d Ubuntu-24.04`, restart, finish Ubuntu account setup, then check `wsl.exe --list --verbose`. Run every Linux component inside the same distribution. If WSLg cannot render cameras or DDS/Gazebo discovery fails, use native Ubuntu 24.04. Do not attempt to build the ROS workspace under OneDrive or /mnt/c.

## Tested Linux stack

Use a single Ubuntu 24.04 environment, either native or WSL2 with working GUI and rendering support. Keep the checkout and builds in the Linux filesystem. The Windows offline suite uses a separate environment.

| Component | Selection |
| --- | --- |
| ROS 2 and Gazebo | Jazzy, Harmonic (gz-sim 8), ros-jazzy-ros-gz |
| PX4-Autopilot | [v1.16.0](https://github.com/PX4/PX4-Autopilot/tree/6ea3539157ca358c70a515878b77077af7d4611d) |
| PX4 Gazebo models | [e05f4312](https://github.com/PX4/PX4-gazebo-models/tree/e05f4312d3f28aa621157610584a4870406cb6d3), selected by the PX4 submodule |
| px4_msgs | [392e831c](https://github.com/PX4/px4_msgs/tree/392e831c1f659429ca83902e66820d7094591410), release/1.16 |
| Micro XRCE-DDS Agent | [v2.4.3](https://github.com/eProsima/Micro-XRCE-DDS-Agent/tree/73622810d984349b80bbac0ef55fc0b694d62222) |

[Gazebo supports Jazzy and Harmonic](https://gazebosim.org/docs/harmonic/ros_installation/). [PX4's DDS guide](https://docs.px4.io/v1.16/en/middleware/uxrce_dds.html) lists Agent v2.4.3 for Jazzy. All eight message definitions used here matched byte for byte at the selected revisions. The build repeats this comparison. It checks OffboardControlMode in msg/ and the other seven in msg/versioned/. VehicleStatus alone uses the _v1 suffix. A schema match cannot establish DDS discovery or rendering.

## One-time setup

Start with [the ROS 2 Jazzy Ubuntu installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), including the ROS apt repository, desktop and development tools. Use a clean shell without a Python virtual environment. The following instructions assume this working tree is at `~/AeroDock` and PX4 will live alongside it. The PX4 installer and agent installation change system packages.

```bash
cd ~
sudo apt update
sudo apt install git cmake build-essential ros-dev-tools ros-jazzy-ros-gz-bridge python3-opencv python3-numpy python3-pytest python3-matplotlib python3-venv
git clone --branch main https://github.com/darunr1/AeroDock.git
git clone --recursive --branch v1.16.0 https://github.com/PX4/PX4-Autopilot.git
bash PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx
sudo apt install python3-gz-transport13 python3-gz-msgs10 xvfb xauth ffmpeg
python3 -m venv ~/padlock-gcs
~/padlock-gcs/bin/pip install MAVProxy==1.8.71 future==1.0.0 'numpy<2'
```

Omit clone commands for existing matching checkouts. Review [PX4's installer](https://docs.px4.io/v1.16/en/dev_setup/dev_env_linux_ubuntu.html) first. It modifies packages and Python dependencies. Prefer a disposable Ubuntu environment. Restart as directed. Use ROS-provided Fast DDS and Fast CDR with the agent's own logger. The Ubuntu system logger caused a fmt compilation error on the first hosted build.

```bash
cd ~
git clone --branch v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent
test "$(git rev-parse HEAD)" = 73622810d984349b80bbac0ef55fc0b694d62222
source /opt/ros/jazzy/setup.bash
cmake -S . -B build -DUAGENT_USE_SYSTEM_FASTDDS=ON -DUAGENT_USE_SYSTEM_FASTCDR=ON
cmake --build build --parallel 2
sudo cmake --build build --target install
sudo ldconfig /usr/local/lib/
cd ~/PX4-Autopilot
make px4_sitl_default -j3
cmake --build build/px4_sitl_default --target px4_gz_plugins
```

Build the ROS packages. The script checks the PX4 revision, clones the pinned message package into the ignored workspace path if absent and compares the message files before building. It leaves differing checkouts untouched.

```bash
cd ~/AeroDock
source /opt/ros/jazzy/setup.bash
bash scripts/build_ros.sh
source ros2_ws/install/setup.bash
source scripts/harmonic.sh
ros2 pkg executables padlock
python3 scripts/doctor.py
python3 -m pytest -q -m sitl
```

Expect `padlock check_streams` and `padlock sitl`. If the checkouts are elsewhere, export absolute `PX4_DIR` and `AGENT_DIR` paths. Keep ROS Python separate from the offline venv. In each new terminal source scripts/harmonic.sh after the ROS overlay. This selects the system Gazebo command when the ROS vendor CLI lacks the sim subcommand.

## Automated gate sequence

From `~/AeroDock`, source ROS, the workspace and `scripts/harmonic.sh` as above. To reproduce the hosted profile on Ubuntu, run the following in the same shell.

```bash
export LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
xvfb-run -a python3 scripts/sitl.py calibrate --headless
xvfb-run -a python3 scripts/sitl.py nominal_01 --record --headless
xvfb-run -a python3 scripts/sitl.py descent_long --record --headless
```

With software rendering enabled the launcher builds a temporary model overlay in each trial. The mounted camera runs at 640 × 480 with a requested 20 Hz rate. The world requests 0.6 real-time factor. It omits the unused GStreamer and optical-flow plugins. PX4 control parameters, the camera mount, optics and the guidance time limits stay the same. The stock profile can be selected by unsetting LIBGL_ALWAYS_SOFTWARE. Always calibrate the selected profile before flight. The target control cadence is approximately 20 Hz **in simulator time**.

The [SITL workflow](../.github/workflows/sitl.yml) defines the Ubuntu installation, including the ROS and OSRF repositories, PX4 Python environment and DDS build. Use [GitHub Actions](https://github.com/darunr1/AeroDock/actions/workflows/sitl.yml) to review runs or start a validation manually on `main`. A full validation runs six independent five-case batches plus one diagnostic job. Each host must pass the ROS checks and calibration before flight. Each produces a separate artifact even on failure. Evaluation assembles only matching batch numbers and source revisions.

For manual evaluation of downloaded artifacts, extract each into a folder named after its artifact under attempts. Run `python scripts/collect.py attempts results/paired` followed by `python -m padlock.benchmark --sitl results/paired/feedback results/paired/baseline` with PYTHONPATH set as in the README. A diagnostics-only launch omits the benchmark. The sequential commands below use the same plan without batching.

The flight launcher starts a local MAVProxy ground station on loopback UDP 14550 to monitor PX4 and record a telemetry log. Keep the port free. Set MAVPROXY to an absolute executable path if installed elsewhere. PX4 preflight checks remain enabled.

Use one simulation instance. Close all manual smoke-test processes first. Start in `~/AeroDock` with the two setup.bash files sourced. Each launch prints a new results/sitl/UTC directory. On a machine without a display, prefix each invocation with `LIBGL_ALWAYS_SOFTWARE=1 xvfb-run -a` and append `--headless`. Software rendering may be slow. Follow the [validation protocol](validation.md) before continuing to the next gate.

```bash
python3 scripts/sitl.py calibrate
# Inspect streams.log, fixture.log, fixture*.png and calibration.csv.
python3 scripts/sitl.py nominal_01
# Check the mission, detector, disarm, trajectory and truth before continuing.
python3 scripts/sitl.py suite
PRIMARY=$(dirname "$(ls -t results/sitl/*/suite.json | head -1)")
python3 scripts/sitl.py suite --baseline
BASELINE=$(dirname "$(ls -t results/sitl/*/suite.json | head -1)")
# Check the paths against the two printed run directories.
printf '%s\n' "$PRIMARY" "$BASELINE"
python3 -m padlock.benchmark --sitl "$PRIMARY" "$BASELINE"
for fault in stale invalid wrong; do
  python3 scripts/sitl.py descent_short --fault "$fault"
done
python3 scripts/sitl.py nominal_08 --fault telemetry
```

Supply only the primary directory to analyze one suite. The launcher reports process and confirmation failures. **Always run the scorer**, even for a nonzero launcher exit. It separately evaluates the acceptance thresholds. The full suite has 10 nominal and 5 interruption slots. Logs contain simulated seconds and monotonic wall elapsed seconds. A null seed means there is no seeded scenario randomness. Gazebo and OS scheduling are not deterministic.

The launcher sets ROS domain 42, local discovery, a unique DDS namespace and Gazebo partition, agent port 18888, the default world and the stock downward-camera airframe. A fresh PX4 working directory prevents settings from carrying over. Ctrl+C signals the process groups started by the launcher, followed by bounded termination if needed. Keep the raw directories outside Git. The agent, PX4, bridge, clock, stream checker, recorder and mission write separate logs. A launch failure before arming is still a failed slot in a planned suite.

Start with `px4.log`, `agent.log`, `topics.txt` and `streams.log` for discovery issues. Check that the world clock advances and that the model and image paths match the camera launch defaults. Inspect `truth.log` if the independent recorder fails. For a mode or arm timeout, review preflight messages, Offboard mode, estimator validity, command acknowledgements and heartbeat timing. Preserve PX4's rootfs/log data. Do not bypass checks.

## Optional read-only smoke test

Use four terminals on the same host with the default ROS domain and one simulation instance. Leave the first three running during the check.

**1. Start the DDS agent.**

```bash
MicroXRCEAgent udp4 -p 8888
```

**2. Launch the [stock downward-camera X500](https://docs.px4.io/v1.16/en/sim_gazebo_gz/vehicles.html).**

```bash
cd ~/PX4-Autopilot
make px4_sitl gz_x500_mono_cam_down
```

**3. Wait for the default world, add the pad once and start the camera bridge.**

```bash
cd ~/AeroDock
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
bash scripts/spawn_pad.sh
gz topic -l | grep -E '/(image|camera_info)$'
ros2 launch padlock camera.launch.py
```

The spawn service should return `data: true`. The [pad generator](../simulation/pad.py) builds a 32 cm tag with a 4 cm white border on each side at Gazebo ENU (0.6, −0.3) m. The existing ground plane provides the collision surface. The [camera launch file](../ros2_ws/src/padlock/launch/camera.launch.py) defaults to the first vehicle in the default world. If the listed paths differ, pass the actual topics using `image_topic:=/actual/image` and `info_topic:=/actual/camera_info` on the launch command.

**4. Run the read-only check.**

```bash
cd ~/AeroDock
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 run padlock check_streams
```

An exit code of zero requires three consecutive advancing samples per stream with receipts in the last second, matching image and calibration dimensions, positive focal lengths, valid local XYZ, and vehicle status without an active failsafe. Individual source clocks are checked independently. No timestamp synchronization or tag detection is inferred. A timeout after 60 seconds reports missing or invalid streams and exits nonzero.

| Stream | First diagnostic |
| --- | --- |
| `/fmu/out/vehicle_status_v1` | Check the agent for a connected client and run `ros2 topic list`. The selected status definition is version 1. |
| `/fmu/out/vehicle_local_position` | Wait for estimator initialization. Inspect `xy_valid` and `z_valid` with `ros2 topic echo /fmu/out/vehicle_local_position --qos-reliability best_effort --once`. |
| `/padlock/image` | Check the unpaused simulation, graphics renderer and actual Gazebo image topic. |
| `/padlock/camera_info` | Confirm the calibration topic for the same sensor and the reported resolution. |

Stop the bridge and agent with Ctrl+C and exit PX4 with `shutdown` at the PX4 prompt. Save the package versions and stream output. Never substitute offline camera intrinsics for Gazebo calibration.
