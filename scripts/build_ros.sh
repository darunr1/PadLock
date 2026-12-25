#!/usr/bin/env bash
# Run from a shell with ROS Jazzy sourced, after PX4 has been cloned.
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
px4="${PX4_DIR:-$HOME/PX4-Autopilot}"
px4_ref=6ea3539157ca358c70a515878b77077af7d4611d
msgs_ref=392e831c1f659429ca83902e66820d7094591410

if [[ "${ROS_DISTRO:-}" != jazzy ]]; then
    echo "Source /opt/ros/jazzy/setup.bash before building." >&2
    exit 1
fi
if [[ "$(git -C "$px4" rev-parse HEAD)" != "$px4_ref" ]]; then
    echo "Expected PX4 v1.16.0 in $px4. Set PX4_DIR for a different path." >&2
    exit 1
fi
cd "$root/ros2_ws"
if [[ ! -e src/px4_msgs ]]; then
    git clone --no-checkout https://github.com/PX4/px4_msgs.git src/px4_msgs
    git -C src/px4_msgs checkout --detach "$msgs_ref"
fi
if [[ "$(git -C src/px4_msgs rev-parse HEAD)" != "$msgs_ref" ]]; then
    echo "Existing px4_msgs differs from $msgs_ref. Leaving it unchanged." >&2
    exit 1
fi
if [[ "$(git -C "$px4/Tools/simulation/gz" rev-parse HEAD)" != e05f4312d3f28aa621157610584a4870406cb6d3 ]]; then
    echo "Check the pinned Gazebo submodule." >&2
    exit 1
fi
for msg in VehicleLocalPosition VehicleStatus VehicleLandDetected VehicleCommand VehicleAttitude VehicleCommandAck TrajectorySetpoint; do
    cmp "$px4/msg/versioned/$msg.msg" "src/px4_msgs/msg/$msg.msg"
done
cmp "$px4/msg/OffboardControlMode.msg" src/px4_msgs/msg/OffboardControlMode.msg
ros2 pkg prefix ros_gz_bridge
colcon build --symlink-install --packages-up-to padlock
