"""Run the upstream online SLAM Toolbox launch against namespaced sim topics."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetRemap


def generate_launch_description():
    share = Path(get_package_share_directory("slam_toolbox"))
    upstream = share / "launch/online_async_launch.py"
    use_sim_time = LaunchConfiguration("use_sim_time")
    params = LaunchConfiguration("slam_params_file")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("slam_params_file", default_value=str(Path(__file__).with_name("slam_toolbox_ros2.yaml"))),
        GroupAction(actions=[
            SetRemap(src="/scan", dst="/puppypi/scan"),
            SetRemap(src="/map", dst="/puppypi/map"),
            SetRemap(src="/tf", dst="/puppypi/tf"),
            SetRemap(src="/tf_static", dst="/puppypi/tf_static"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(upstream)),
                launch_arguments={"use_sim_time": use_sim_time,
                                  "slam_params_file": params}.items(),
            ),
        ]),
    ])
