"""Run with the built ROS overlay. No DDS traffic or flight commands."""

import math
import pytest

pytestmark = pytest.mark.sitl


def test_equal_status_timestamp_cannot_extend_health_or_hide_failsafe():
    pytest.importorskip("rclpy")
    from padlock.sitl import Adapter
    from px4_msgs.msg import VehicleStatus

    adapter = Adapter.__new__(Adapter)
    key = "vehicle_status_v1"
    adapter.data = {key: (1000, VehicleStatus(), 1.25)}
    adapter.bad, adapter.duplicates = set(), set()
    adapter.save(key, VehicleStatus(failsafe=True), 1000)
    assert adapter.data[key][1].failsafe and adapter.data[key][2] == 1.25
    assert not adapter.bad
    adapter.save(key, VehicleStatus(), 999)
    adapter.save(key, VehicleStatus(), 1000)
    assert key in adapter.bad and adapter.data[key][2] == 1.25
    adapter.save(key, VehicleStatus(), 1001)
    assert not adapter.bad and adapter.data[key][0] == 1001


def test_generated_messages_and_guard(monkeypatch):
    pytest.importorskip("rclpy")
    from padlock.sitl import request, setpoint, namespace
    from padlock.mission import Command, Phase
    from px4_msgs.msg import VehicleStatus
    from rclpy.serialization import serialize_message, deserialize_message

    assert VehicleStatus.MESSAGE_VERSION == 1
    msg = setpoint(Command(Phase.DESCEND, 0.1, 0.2, 0.3), 1234)
    out = deserialize_message(serialize_message(msg), type(msg))
    assert list(out.velocity) == pytest.approx([0.1, 0.2, 0.3])
    assert all(math.isnan(x) for x in (*out.position, *out.acceleration, out.yaw))
    assert [request(k, 1).command for k in ("arm", "land", "mode")] == [400, 21, 176]
    monkeypatch.delenv("PADLOCK_PX4_PID", raising=False)
    with pytest.raises(RuntimeError):
        namespace()


def test_launch_camera_defaults():
    pytest.importorskip("rclpy")
    from launch import LaunchContext
    from launch.launch_description_sources import PythonLaunchDescriptionSource
    from ament_index_python.packages import get_package_share_directory
    from pathlib import Path

    path = Path(get_package_share_directory("padlock")) / "launch" / "camera.launch.py"
    desc = PythonLaunchDescriptionSource(str(path)).get_launch_description(
        LaunchContext()
    )
    assert {a.name for a in desc.get_launch_arguments()} == {
        "image_topic",
        "info_topic",
    }
