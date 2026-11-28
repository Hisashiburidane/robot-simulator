"""Launch the Humble Nav2 stack against the simulator's native ROS topics."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from nav2_common.launch import RewrittenYaml

from sim.engine import BASE_COLLISION_RADIUS


def generate_launch_description():
    share = Path(get_package_share_directory("nav2_bringup"))
    params = RewrittenYaml(
        source_file=str(share / "params/nav2_params.yaml"),
        param_rewrites={
            "base_frame_id": "base_link",
            "robot_radius": str(BASE_COLLISION_RADIUS),
            "inflation_radius": "0.85",
            "update_min_d": "0.1",
            "update_min_a": "0.1",
        },
        convert_types=True,
    )
    return LaunchDescription([
        DeclareLaunchArgument("map", description="Absolute path to a Nav2 map YAML file"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch/bringup_launch.py")),
            launch_arguments={
                "map": LaunchConfiguration("map"),
                "params_file": params,
                "use_sim_time": "true",
                "slam": "False",
                "use_composition": "False",
                "autostart": "true",
            }.items(),
        ),
    ])
