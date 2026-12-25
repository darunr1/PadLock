# PX4 and ROS 2 stream check

**Status — unverified on Linux.** This first integration check runs a stock simulated X500, spawns a marker and checks for usable telemetry and camera data. It leaves the model on the ground. No flight hardware is needed. An image of the marker is not required for this check.

## Candidate stack

Use a single Ubuntu 24.04 environment, either native or WSL2 with working GUI and rendering support. Keep the checkout and builds in the Linux filesystem. The Windows offline suite uses a separate environment.

| Component | Selection |
| --- | --- |
| ROS 2 and Gazebo | Jazzy, Harmonic (gz-sim 8), ros-jazzy-ros-gz |
| PX4-Autopilot | [v1.16.0](https://github.com/PX4/PX4-Autopilot/tree/6ea3539157ca358c70a515878b77077af7d4611d) |
| PX4 Gazebo models | [e05f4312](https://github.com/PX4/PX4-gazebo-models/tree/e05f4312d3f28aa621157610584a4870406cb6d3), selected by the PX4 submodule |
| px4_msgs | [392e831c](https://github.com/PX4/px4_msgs/tree/392e831c1f659429ca83902e66820d7094591410), release/1.16 |
| Micro XRCE-DDS Agent | [v2.4.3](https://github.com/eProsima/Micro-XRCE-DDS-Agent/tree/73622810d984349b80bbac0ef55fc0b694d62222) |

[Gazebo lists Jazzy and Harmonic as a supported pair](https://gazebosim.org/docs/harmonic/ros_installation/). This avoids the alternate bridge packages required with the proposed Humble and Harmonic pairing. [PX4's DDS guide](https://docs.px4.io/v1.16/en/middleware/uxrce_dds.html) specifies a 2.x agent for this client. The two message definitions used here matched byte for byte at the selected revisions. Runtime compatibility, rendering and DDS discovery still need verification.

## One-time setup

Start with [the ROS 2 Jazzy Ubuntu installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), including the ROS apt repository, desktop and development tools. Use a clean shell without a Python virtual environment. The following instructions assume this working tree is at `~/PadLock` and PX4 will live alongside it. The PX4 installer and agent installation change system packages.

```bash
cd ~
sudo apt update
sudo apt install git cmake build-essential ros-dev-tools ros-jazzy-ros-gz python3-opencv python3-numpy python3-pytest
git clone --recursive --branch v1.16.0 https://github.com/PX4/PX4-Autopilot.git
bash PX4-Autopilot/Tools/setup/ubuntu.sh --no-nuttx
```

After the [PX4 environment setup](https://docs.px4.io/v1.16/en/dev_setup/dev_env_linux_ubuntu.html), restart Ubuntu as directed by the installer. Build the agent in a fresh terminal before sourcing ROS.

```bash
cd ~
git clone --branch v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent
cmake -S . -B build
cmake --build build --parallel 2
sudo cmake --build build --target install
sudo ldconfig /usr/local/lib/
```

Build the ROS packages. The script checks the PX4 revision, clones the pinned message package into the ignored workspace path if absent and compares the message files before building. It leaves differing checkouts untouched.

```bash
cd ~/PadLock
source /opt/ros/jazzy/setup.bash
bash scripts/build_ros.sh
source ros2_ws/install/setup.bash
ros2 pkg executables padlock
```

Expect `padlock check_streams`. If PX4 is elsewhere, set `PX4_DIR` for the script and use that directory in terminal 2.

## Run the smoke test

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
cd ~/PadLock
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
bash scripts/spawn_pad.sh
gz topic -l | grep -E '/(image|camera_info)$'
ros2 launch padlock camera.launch.py
```

The spawn service should return `data: true`. The [pad generator](../simulation/pad.py) builds a 32 cm tag with a 4 cm white border on each side at Gazebo ENU (0.6, −0.3) m. The existing ground plane provides the collision surface. The [camera launch file](../ros2_ws/src/padlock/launch/camera.launch.py) defaults to the first vehicle in the default world. If the listed paths differ, pass the actual topics using `image_topic:=/actual/image` and `info_topic:=/actual/camera_info` on the launch command.

**4. Run the read-only check.**

```bash
cd ~/PadLock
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

Stop the bridge and agent with Ctrl+C and exit PX4 with `shutdown` at the PX4 prompt. Record the ROS package versions and stream check output on the first working Linux run before integrating live perception. The offline camera intrinsics must never be substituted for Gazebo calibration.
