"""ROS 2 Humble launch entry for the WebSocket-to-native adapter."""

from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    adapter = Path(__file__).with_name("ros2_adapter.py")
    namespace = LaunchConfiguration("namespace")
    url = LaunchConfiguration("url")
    cmd_topic = LaunchConfiguration("cmd_topic")
    camera = LaunchConfiguration("camera")
    return LaunchDescription([
        DeclareLaunchArgument("namespace", default_value="puppypi"),
        DeclareLaunchArgument("url", default_value="ws://127.0.0.1:9090"),
        DeclareLaunchArgument("cmd_topic", default_value="/cmd_vel"),
        DeclareLaunchArgument("camera", default_value="false"),
        ExecuteProcess(
            cmd=[sys.executable, str(adapter), "--url", url, "--namespace", namespace,
                 "--cmd-topic", cmd_topic],
            additional_env={"PUPPYPI_CAMERA": camera},
            output="screen",
        ),
    ])
