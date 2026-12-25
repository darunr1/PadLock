"""Bridge only Gazebo -> ROS camera data for the stock PX4 model."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    base = "/world/default/model/x500_mono_cam_down_0/link/camera_link/sensor/imager"
    image = LaunchConfiguration("image_topic")
    info = LaunchConfiguration("info_topic")
    return LaunchDescription(
        [
            DeclareLaunchArgument("image_topic", default_value=base + "/image"),
            DeclareLaunchArgument("info_topic", default_value=base + "/camera_info"),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                arguments=[
                    [image, "@sensor_msgs/msg/Image[gz.msgs.Image"],
                    [info, "@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"],
                ],
                remappings=[(image, "/padlock/image"), (info, "/padlock/camera_info")],
                output="screen",
            ),
        ]
    )
